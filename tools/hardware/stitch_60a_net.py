"""Stitch one representative pad per high-current net into its pour via.

The 60A path needs a continuous copper route:
  input lug J1101.p1 -> fuse R1123.p1/p2 -> DC+ pour -> each HS drain (Q.p9)
  -> phase pour -> each LS drain (Q.p9) -> motor lug J1102
  -> shunt (R112x) -> BATN pour -> input lug J1101.p2
Each net needs at least one via bridging F.Cu (pads) to the inner/bottom pour.
"""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.55
DRILL = 0.3

# For each net, pick a target pad to stitch (ref, pad_number).
NET_PAD = {
    # DC+ input chain
    "/Motor 1 power cell/M1_BATP_IN": ("J1101", "1"),
    "/M1_BATP": ("Q1101", "9"),
    # Phases: HS source to LS drain + motor lug
    "/M1_PHASE_A": ("J1102", "1"),
    "/M1_PHASE_B": ("J1102", "2"),
    "/M1_PHASE_C": ("J1102", "3"),
    # BATN return
    "/M1_BATN": ("J1101", "2"),
}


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
    for netname, (ref, num) in NET_PAD.items():
        net = board.FindNet(netname)
        if net is None:
            print(f"NET MISSING: {netname}")
            continue
        fp = board.FindFootprintByReference(ref)
        pad = None
        for pp in fp.Pads():
            if pp.GetNumber() == num and pp.GetNetCode() == net.GetNetCode():
                pad = pp
                break
        if pad is None:
            print(f"PAD MISSING: {ref}.{num} on {netname}")
            continue
        pos = pad.GetPosition()
        x, y = round(mm(pos.x), 2), round(mm(pos.y), 2)
        if (x, y) in existing:
            print(f"already stitched {netname} at ({x},{y})")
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
        print(f"stitched {netname} at {ref}.{num} ({x},{y})")

    pcbnew.SaveBoard(str(args.output), board)
    print(f"stitched={added} saved={args.output}")


if __name__ == "__main__":
    main()

