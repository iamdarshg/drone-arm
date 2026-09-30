#!/usr/bin/env python3
"""Remove off-board C1130 and restore J1103 as a rigid 2.54 mm debug header."""

from pathlib import Path
import sys

import pcbnew


LIBRARY = Path(r"C:\Program Files\KiCad\9.0\share\kicad\footprints\Connector_PinHeader_2.54mm.pretty")
NAME = "PinHeader_1x05_P2.54mm_Vertical"


def main():
    source, output = map(Path, sys.argv[1:3])
    board = pcbnew.LoadBoard(str(source))
    old_header = next(fp for fp in board.GetFootprints() if fp.GetReference() == "J1103")
    old_cap = next(fp for fp in board.GetFootprints() if fp.GetReference() == "C1130")
    before = {
        fp.GetReference(): (fp.GetPosition().x, fp.GetPosition().y, fp.GetOrientationDegrees())
        for fp in board.GetFootprints() if fp.GetReference() not in {"J1103", "C1130"}
    }
    new_header = pcbnew.FootprintLoad(str(LIBRARY), NAME)
    if new_header is None:
        raise SystemExit(f"Could not load {NAME}")
    new_header.SetReference("J1103")
    new_header.SetValue("LOCAL_SWD")
    # Start outside the board; the following full-cell bounce places it with everything else.
    new_header.SetPosition(pcbnew.VECTOR2I_MM(-15.0, 20.0))
    old_nets = {pad.GetNumber(): pad.GetNet() for pad in old_header.Pads()}
    for pad in new_header.Pads():
        pad.SetNet(old_nets[pad.GetNumber()])
    board.Remove(old_header)
    board.Remove(old_cap)
    board.Add(new_header)
    after = {
        fp.GetReference(): (fp.GetPosition().x, fp.GetPosition().y, fp.GetOrientationDegrees())
        for fp in board.GetFootprints() if fp.GetReference() not in {"J1103", "C1130"}
    }
    if before != after:
        raise SystemExit("Unexpected hand-placement change during preparation")
    output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(output), board)
    pads = sorted(new_header.Pads(), key=lambda pad: int(pad.GetNumber()))
    spacing = pcbnew.ToMM(pads[1].GetPosition().y - pads[0].GetPosition().y)
    print(f"removed=C1130 debug_header={NAME} pitch_mm={abs(spacing):.3f} hand_placement_preserved=PASS")
    print(f"saved={output}")


if __name__ == "__main__":
    main()
