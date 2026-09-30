"""Relocate IC6/IC7/IC8 pad-7 SDA vias off-pad to a fabricable 0.55/0.3 via."""

import argparse
from pathlib import Path
import pcbnew


MM = pcbnew.FromMM
MOVE = {
    "IC6": ((13.82, 18.72),),
    "IC7": ((24.68, 18.72),),
    "IC8": ((18.62, 18.72),),
}
VIA_DIA = 0.55
DRILL = 0.3


def mm(v): return pcbnew.ToMM(v)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    sda = board.FindNet("Net-(IC10-SDA)")
    changed = []
    for ref, (target,) in MOVE.items():
        pad = [p for p in board.FindFootprintByReference(ref).Pads() if p.GetNumber() == "7"][0]
        pp = pad.GetPosition()
        via = None
        for t in board.GetTracks():
            if t.Type() != pcbnew.PCB_VIA_T or t.GetNetCode() != sda.GetNetCode():
                continue
            tp = t.GetPosition()
            if abs(mm(tp.x) - mm(pp.x)) < 0.1 and abs(mm(tp.y) - mm(pp.y)) < 0.1:
                via = t
                break
        if via is None:
            print(f"{ref}: no via on pad7, skipping")
            continue
        tx, ty = target
        via.SetPosition(pcbnew.VECTOR2I(MM(tx), MM(ty)))
        via.SetWidth(MM(VIA_DIA)); via.SetDrill(MM(DRILL))
        seg = pcbnew.PCB_TRACK(board)
        seg.SetNet(sda); seg.SetLayer(pcbnew.F_Cu); seg.SetWidth(MM(0.35))
        seg.SetStart(pcbnew.VECTOR2I(MM(mm(pp.x)), MM(mm(pp.y))))
        seg.SetEnd(pcbnew.VECTOR2I(MM(tx), MM(ty)))
        board.Add(seg)
        changed.append((ref, round(mm(pp.x),2), round(mm(pp.y),2), tx, ty))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"moved={len(changed)} saved={args.output}")
    for row in changed:
        print(f"  {row[0]} pad7({row[1]},{row[2]}) -> via({row[3]},{row[4]}) 0.55/0.3")


if __name__ == "__main__":
    main()

