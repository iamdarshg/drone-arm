#!/usr/bin/env python3
"""Add GND stitching vias in legally clear spots to tie zone islands together.

The compact main candidate carries GND pours on F.Cu/B.Cu/In1.Cu. Dense signal
routing splits the F.Cu pour into islands; a through GND via dropped in a clear
spot ties an island to the inner planes. This pass scans a grid, keeps only
spots whose via body clears every foreign pad/track/via on every copper layer,
and caps the total so it stays conservative.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pcbnew


VIA_D = 0.6
VIA_DRILL = 0.3
CLEARANCE = 0.125
MARGIN = 0.5
STEP = 1.5
MAX_VIAS = 60
GND = "/GND"


def to_mm(v: int) -> float:
    return pcbnew.ToMM(v)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    if length2 == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    gnd = board.FindNet(GND)
    if gnd is None:
        raise SystemExit("no /GND net")
    required_via = VIA_D / 2 + CLEARANCE
    required_hole = VIA_DRILL / 2 + 0.25  # hole-to-hole

    items = []
    for t in list(board.GetTracks()):
        if isinstance(t, pcbnew.PCB_VIA):
            p = t.GetPosition()
            items.append(("via", t.GetNetCode(), to_mm(p.x), to_mm(p.y), to_mm(t.GetWidth(pcbnew.F_Cu)) / 2 + CLEARANCE, to_mm(t.GetDrill()) / 2 + 0.25))
        else:
            items.append(("seg", t.GetNetCode(), to_mm(t.GetStart().x), to_mm(t.GetStart().y), to_mm(t.GetEnd().x), to_mm(t.GetEnd().y), to_mm(t.GetWidth()) / 2 + CLEARANCE))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            bbox = pad.GetBoundingBox()
            items.append(("rect", pad.GetNetCode(), to_mm(bbox.GetLeft()), to_mm(bbox.GetTop()), to_mm(bbox.GetRight()), to_mm(bbox.GetBottom())))

    edges = board.GetBoardEdgesBoundingBox()
    left = to_mm(edges.GetLeft()) + 1.0
    right = to_mm(edges.GetRight()) - 1.0
    top = to_mm(edges.GetTop()) + 1.0
    bottom = to_mm(edges.GetBottom()) - 1.0

    def clear(x, y):
        for it in items:
            if it[1] == gnd.GetNetCode():
                continue
            kind = it[0]
            if kind == "via":
                if math.hypot(x - it[2], y - it[3]) < required_via + (it[4] - CLEARANCE):
                    return False
                if math.hypot(x - it[2], y - it[3]) < required_hole + (it[5] - 0.25):
                    return False
            elif kind == "seg":
                if seg_dist(x, y, it[2], it[3], it[4], it[5]) < required_via + (it[6] - CLEARANCE):
                    return False
            else:  # rect
                dx = max(it[2] - x, 0, x - it[4])
                dy = max(it[3] - y, 0, y - it[5])
                if math.hypot(dx, dy) < required_via:
                    return False
        return True

    added = []
    y = top
    while y <= bottom and len(added) < MAX_VIAS:
        x = left
        while x <= right and len(added) < MAX_VIAS:
            if clear(x, y):
                via = pcbnew.PCB_VIA(board)
                via.SetPosition(pcbnew.VECTOR2I_MM(x, y))
                via.SetWidth(pcbnew.FromMM(VIA_D))
                via.SetDrill(pcbnew.FromMM(VIA_DRILL))
                via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
                via.SetNet(gnd)
                board.Add(via)
                added.append([round(x, 2), round(y, 2)])
                items.append(("via", gnd.GetNetCode(), x, y, required_via, required_hole))
            x += STEP
        y += STEP

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(args.output), board)
    print(json.dumps({"added_gnd_vias": len(added), "output": str(args.output)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
