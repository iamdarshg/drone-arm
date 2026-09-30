"""Remove the stale input-lug stub that points at the old J1101 pad1 position."""

import argparse
from pathlib import Path
import pcbnew


def mm(v): return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    removed = []
    for t in list(board.GetTracks()):
        if t.Type() == pcbnew.PCB_VIA_T:
            continue
        s = t.GetStart(); e = t.GetEnd()
        near_old = (abs(mm(s.x)-17.0) < 0.3 and abs(mm(s.y)-6.8) < 0.3) or                    (abs(mm(e.x)-17.0) < 0.3 and abs(mm(e.y)-6.8) < 0.3)
        if near_old:
            board.Remove(t); removed.append((round(mm(s.x),2), round(mm(s.y),2), round(mm(e.x),2), round(mm(e.y),2)))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"removed={len(removed)} saved={args.output}")


if __name__ == "__main__":
    main()

