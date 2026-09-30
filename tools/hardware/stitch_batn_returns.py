#!/usr/bin/env python3
"""Connect the shunt-return vias to the existing B.Cu BATN pour."""

import argparse
from pathlib import Path
import pcbnew


MM = pcbnew.FromMM


def main():
    p = argparse.ArgumentParser(); p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    batn = board.FindNet("/M1_BATN")
    for shunt in ("R1120", "R1121", "R1122"):
        fp = board.FindFootprintByReference(shunt)
        pad = [pp for pp in fp.Pads() if pp.GetNumber() == "2"][0]
        pos = pad.GetPosition()
        x, y = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
        # Short vertical stub up into the existing upper BATN band (ends at y=57).
        track = pcbnew.PCB_TRACK(board)
        track.SetNet(batn); track.SetLayer(pcbnew.B_Cu); track.SetWidth(MM(3.0))
        track.SetStart(pcbnew.VECTOR2I(MM(x), MM(y)))
        track.SetEnd(pcbnew.VECTOR2I(MM(x), MM(50.0)))
        track.SetLocked(True)
        board.Add(track)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} stitched=BATN")


if __name__ == "__main__": main()
