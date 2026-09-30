"""Stitch the six open 60A pads into their pours with via-in-pad (no lug move)."""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.55
DRILL = 0.3
# (ref, padnum, netname, pour_layer)
SITES = [
    ("D1101", "1", "/M1_BATN", pcbnew.B_Cu),
    ("D1101", "2", "/M1_BATP", pcbnew.In1_Cu),
    ("J1101", "2", "/M1_BATN", pcbnew.B_Cu),
    ("J1102", "1", "/M1_PHASE_A", pcbnew.In2_Cu),
    ("J1102", "2", "/M1_PHASE_B", pcbnew.In3_Cu),
    ("J1102", "3", "/M1_PHASE_C", pcbnew.In4_Cu),
]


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
    for ref, num, netname, layer in SITES:
        net = board.FindNet(netname)
        fp = board.FindFootprintByReference(ref)
        pad = None
        for pp in list(fp.Pads()):
            if pp.GetNumber() == num and pp.GetNetCode() == net.GetNetCode():
                pad = pp
                break
        if pad is None:
            print(f"MISSING {ref}.{num} on {netname}")
            continue
        pos = pad.GetPosition()
        x, y = round(mm(pos.x), 2), round(mm(pos.y), 2)
        if (x, y) in existing:
            print(f"already {ref}.{num} ({x},{y})")
            continue
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
        via.SetNetCode(pad.GetNetCode())
        via.SetViaType(pcbnew.VIATYPE_THROUGH)
        via.SetWidth(MM(VIA_DIA)); via.SetDrill(MM(DRILL))
        via.SetLayerPair(pcbnew.F_Cu, layer)
        board.Add(via)
        existing.add((x, y))
        added += 1
        print(f"stitched {ref}.{num} {netname} -> layer {layer} ({x},{y})")

    pcbnew.SaveBoard(str(args.output), board)
    print(f"stitched={added} saved={args.output}")


if __name__ == "__main__":
    main()

