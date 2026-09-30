#!/usr/bin/env python3
"""Restore full-board GND pours on the compact main candidate.

The canonical Rev-B main boards carry a GND plane on B.Cu and In1.Cu.  The
compacted candidate was derived from a zone-less intermediate, so GND airwires
that the planes are expected to close still show up.  This pass recreates the
two pours over the current Edge.Cuts envelope and refills them.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM
ZONE_LAYERS = (
    ("F.Cu", pcbnew.F_Cu),
    ("B.Cu", pcbnew.B_Cu),
    ("In1.Cu", pcbnew.In1_Cu),
)
GND_NET = "/GND"
CLEARANCE_MM = 0.2
MIN_THICKNESS_MM = 0.25
THERMAL_GAP_MM = 0.5
THERMAL_SPOKE_MM = 0.5
EDGE_MARGIN_MM = 0.5


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    gnd = board.FindNet(GND_NET)
    if gnd is None:
        raise SystemExit(f"Board does not contain net {GND_NET!r}")

    for zone in list(board.Zones()):
        board.Remove(zone)

    edges = board.GetBoardEdgesBoundingBox()
    left = pcbnew.ToMM(edges.GetLeft()) + EDGE_MARGIN_MM
    top = pcbnew.ToMM(edges.GetTop()) + EDGE_MARGIN_MM
    right = pcbnew.ToMM(edges.GetRight()) - EDGE_MARGIN_MM
    bottom = pcbnew.ToMM(edges.GetBottom()) - EDGE_MARGIN_MM
    corners = ((left, top), (right, top), (right, bottom), (left, bottom))

    created = []
    for layer_name, layer_id in ZONE_LAYERS:
        zone = pcbnew.ZONE(board)
        zone.SetNet(gnd)
        zone.SetLayer(layer_id)
        zone.SetLocalClearance(MM(CLEARANCE_MM))
        zone.SetMinThickness(MM(MIN_THICKNESS_MM))
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
        zone.SetThermalReliefGap(MM(THERMAL_GAP_MM))
        zone.SetThermalReliefSpokeWidth(MM(THERMAL_SPOKE_MM))
        zone.SetFillMode(pcbnew.ZONE_FILL_MODE_POLYGONS)
        outline = zone.Outline()
        outline.NewOutline()
        for x, y in corners:
            outline.Append(MM(x), MM(y))
        board.Add(zone)
        created.append(layer_name)

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(str(args.output), board)
    print(
        json.dumps(
            {
                "source": str(args.input),
                "output": str(args.output),
                "layers": created,
                "zone_count": len(list(board.Zones())),
                "outline_mm": [right - left, bottom - top],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
