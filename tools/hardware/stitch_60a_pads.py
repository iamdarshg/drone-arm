"""Stitch every 60A-carrying pad into its net's pour with a through-via."""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
# Stage must carry the full 60A path: fuse, MOSFET fingers, shunt links, clamp, lugs.
STAGE = {
    "J1101", "J1102", "R1123", "D1101",
    "Q1101", "Q1102", "Q1103", "Q1104", "Q1105", "Q1106",
    "R1120", "R1121", "R1122",
}
VIA_DIA = 0.6
DRILL = 0.3


def mm(v):
    return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    existing = set()
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            pos = t.GetPosition()
            existing.add((round(mm(pos.x), 2), round(mm(pos.y), 2)))

    added = 0
    for f in board.GetFootprints():
        if f.GetReference() not in STAGE:
            continue
        for pad in f.Pads():
            if pad.GetNetCode() <= 0:
                continue
            pos = pad.GetPosition()
            x, y = round(mm(pos.x), 2), round(mm(pos.y), 2)
            if (x, y) in existing:
                continue
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            via.SetNetCode(pad.GetNetCode())
            via.SetViaType(pcbnew.VIATYPE_THROUGH)
            via.SetWidth(MM(VIA_DIA)); via.SetDrill(MM(DRILL))
            via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
            board.Add(via)
            existing.add((x, y))
            added += 1

    pcbnew.SaveBoard(str(args.output), board)
    print(f"stitched_vias={added} saved={args.output}")


if __name__ == "__main__":
    main()

