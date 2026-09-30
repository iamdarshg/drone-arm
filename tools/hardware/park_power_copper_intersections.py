#!/usr/bin/env python3
"""Park low-current footprints that intersect the frozen 60 A copper."""

import argparse
from pathlib import Path
import pcbnew


def main():
    p = argparse.ArgumentParser(); p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args(); board = pcbnew.LoadBoard(str(args.input))
    poses = {"PS1101": (72.0, 50.0), "C1130": (90.0, 50.0), "R1157": (108.0, 50.0),
             "R1102": (72.0, 66.0)}
    for ref, (x, y) in poses.items():
        fp = board.FindFootprintByReference(ref)
        fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
    debug = board.FindFootprintByReference("J1103")
    debug.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(126.0), pcbnew.FromMM(50.0)))
    for index, pad in enumerate(debug.Pads()):
        pad.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(126.0 + index * 2.54), pcbnew.FromMM(50.0)))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} parked=PS1101,C1130,R1157,J1103")


if __name__ == "__main__": main()
