#!/usr/bin/env python3
"""Stitch every F.Cu /GND zone island to the inner planes with a clear via.

A refill can split the F.Cu ground pour into islands; any island that has no
pad/via of its own is reported by DRC as an unconnected zone. This places one
GND via inside each F.Cu GND island at a legally clear spot so the island ties
to the B.Cu/In1.Cu return planes.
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
GND = "/GND"


def to_mm(v):
    return pcbnew.ToMM(v)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    gnd = board.FindNet(GND)
    if gnd is None:
        raise SystemExit("no /GND")
    vgap = VIA_D / 2 + CLEARANCE
    hgap = VIA_DRILL / 2 + 0.25

    obstacles = []
    for t in list(board.GetTracks()):
        if isinstance(t, pcbnew.PCB_VIA):
            p = t.GetPosition()
            obstacles.append(("c", t.GetNetCode(), to_mm(p.x), to_mm(p.y), to_mm(t.GetWidth(pcbnew.F_Cu)) / 2 + CLEARANCE, to_mm(t.GetDrill()) / 2 + 0.25))
        else:
            obstacles.append(("s", t.GetNetCode(), to_mm(t.GetStart().x), to_mm(t.GetStart().y), to_mm(t.GetEnd().x), to_mm(t.GetEnd().y), to_mm(t.GetWidth()) / 2 + CLEARANCE))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            b = pad.GetBoundingBox()
            obstacles.append(("r", pad.GetNetCode(), to_mm(b.GetLeft()), to_mm(b.GetTop()), to_mm(b.GetRight()), to_mm(b.GetBottom())))

    def seg_d(px, py, ax, ay, bx, by):
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def clear(x, y):
        for o in obstacles:
            if o[1] == gnd.GetNetCode():
                continue
            if o[0] == "c":
                if math.hypot(x - o[2], y - o[3]) < vgap + (o[4] - CLEARANCE):
                    return False
                if math.hypot(x - o[2], y - o[3]) < hgap + (o[5] - 0.25):
                    return False
            elif o[0] == "s":
                if seg_d(x, y, o[2], o[3], o[4], o[5]) < vgap + (o[6] - CLEARANCE):
                    return False
            else:
                dx = max(o[2] - x, 0, x - o[4])
                dy = max(o[3] - y, 0, y - o[5])
                if math.hypot(dx, dy) < vgap:
                    return False
        return True

    added = 0
    for zone in board.Zones():
        if str(zone.GetNetname()) != GND or not zone.IsOnLayer(pcbnew.F_Cu):
            continue
        polys = zone.GetFilledPolysList(pcbnew.F_Cu)
        gnd_points = []
        for t in list(board.GetTracks()):
            if isinstance(t, pcbnew.PCB_VIA) and t.GetNetCode() == gnd.GetNetCode():
                gnd_points.append(t.GetPosition())
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                if pad.GetNetCode() == gnd.GetNetCode():
                    gnd_points.append(pad.GetPosition())
        for i in range(polys.OutlineCount()):
            chain = polys.COutline(i)
            pts = [(to_mm(chain.CPoint(j).x), to_mm(chain.CPoint(j).y)) for j in range(chain.PointCount())]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            if any(polys.Contains(p) for p in gnd_points):
                continue
            candidates = []
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            candidates.append((cx, cy))
            for fx in (0.25, 0.5, 0.75):
                for fy in (0.25, 0.5, 0.75):
                    candidates.append((min(xs) + (max(xs) - min(xs)) * fx, min(ys) + (max(ys) - min(ys)) * fy))
            for x, y in candidates:
                if not polys.Contains(pcbnew.VECTOR2I_MM(x, y)):
                    continue
                if clear(x, y):
                    via = pcbnew.PCB_VIA(board)
                    via.SetPosition(pcbnew.VECTOR2I_MM(x, y))
                    via.SetWidth(pcbnew.FromMM(VIA_D))
                    via.SetDrill(pcbnew.FromMM(VIA_DRILL))
                    via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
                    via.SetNet(gnd)
                    board.Add(via)
                    obstacles.append(("c", gnd.GetNetCode(), x, y, vgap, hgap))
                    added += 1
                    break

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(args.output), board)
    print(json.dumps({"island_vias_added": added, "output": str(args.output)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
