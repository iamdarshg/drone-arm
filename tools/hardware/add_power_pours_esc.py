#!/usr/bin/env python3
"""Convert the load-current copper into filled plane pours under the MOSFETs."""

from __future__ import annotations

import argparse
from pathlib import Path
import pcbnew


MM = pcbnew.FromMM
POWER_LAYER = {
    "/M1_BATP": pcbnew.In1_Cu,
    "/M1_PHASE_A": pcbnew.In2_Cu,
    "/M1_PHASE_B": pcbnew.In3_Cu,
    "/M1_PHASE_C": pcbnew.In4_Cu,
    "/M1_BATN": pcbnew.B_Cu,
}

# Localized pours under the power columns so the inner channels carry the 60 A
# without blanketing signal area. Positive rail runs along the input row and
# high-side drains; each phase gets its own half-bridge column; the negative
# rail stays in the upper band, clear of the through-hole motor lugs.
POUR_POLYS = {
    "/M1_BATP": [(1.2, 2.0), (53.0, 2.0), (53.0, 33.0), (1.2, 33.0)],
    "/M1_PHASE_A": [(2.0, 22.0), (16.5, 22.0), (16.5, 76.0), (2.0, 76.0)],
    "/M1_PHASE_B": [(20.0, 22.0), (34.5, 22.0), (34.5, 76.0), (20.0, 76.0)],
    "/M1_PHASE_C": [(38.0, 22.0), (52.5, 22.0), (52.5, 76.0), (38.0, 76.0)],
    "/M1_BATN": [(1.2, 2.0), (53.0, 2.0), (53.0, 63.5), (1.2, 63.5)],
}


def add_zone(board, name, layer, poly):
    net = board.FindNet(name)
    if net is None:
        raise KeyError(name)
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNetCode(net.GetNetCode())
    zone.SetLocalClearance(MM(0.30))
    zone.SetMinThickness(MM(0.30))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    outline = zone.Outline()
    outline.NewOutline()
    for (x, y) in poly:
        outline.Append(MM(x), MM(y))
    board.Add(zone)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path); parser.add_argument("output", type=Path)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    # Drop the wide trunks; the pours and local stubs replace them.
    fat = []
    for track in list(board.GetTracks()):
        if pcbnew.ToMM(track.GetWidth()) < 2.5:
            continue
        net = track.GetNet()
        name = net.GetNetname() if net else ""
        if name in POWER_LAYER:
            fat.append(track)
    for track in fat:
        board.Remove(track)
    print(f"removed_fat_trunks={len(fat)}", flush=True)

    # Keep the plane inside the power column area and off the outline so the
    # pours do not create copper_edge_clearance flags. The cell is 54.29 x 78.61.
    for name, layer in POWER_LAYER.items():
        add_zone(board, name, layer, POUR_POLYS[name])
    print(f"zones_added={len(POWER_LAYER)}", flush=True)

    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(list(board.Zones()))
    print("filled", flush=True)


    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} zones={len(board.Zones())} tracks={len(board.GetTracks())}")


if __name__ == "__main__":
    main()
