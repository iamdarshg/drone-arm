"""Reposition the power lugs to tightest valid pitch and wire each into its pour."""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
# 12mm copper PTH pad + 0.3mm min clearance => 12.3mm center pitch minimum.
PITCH = 12.3
VIA_DIA = 0.55
DRILL = 0.3
STUB_W = 3.0


def mm(v):
    return pcbnew.ToMM(v)


def set_pad_xy(fp, num, x, y):
    for p in list(fp.Pads()):
        if p.GetNumber() == num:
            p.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            return


def add_track(board, net, layer, a, b, w):
    t = pcbnew.PCB_TRACK(board)
    t.SetNet(net); t.SetLayer(layer); t.SetWidth(MM(w))
    t.SetStart(pcbnew.VECTOR2I(MM(a[0]), MM(a[1])))
    t.SetEnd(pcbnew.VECTOR2I(MM(b[0]), MM(b[1])))
    board.Add(t)


def add_via(board, net, x, y, pair):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    v.SetNetCode(net.GetNetCode()); v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetWidth(MM(VIA_DIA)); v.SetDrill(MM(DRILL)); v.SetLayerPair(*pair)
    board.Add(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    batp_in = board.FindNet("/Motor 1 power cell/M1_BATP_IN")
    batn = board.FindNet("/M1_BATN")
    phA = board.FindNet("/M1_PHASE_A")
    phB = board.FindNet("/M1_PHASE_B")
    phC = board.FindNet("/M1_PHASE_C")

    j1 = board.FindFootprintByReference("J1101")
    j2 = board.FindFootprintByReference("J1102")

    # J1101: 2 pads, center at (27.15, 6.8), pitch 12.3 => pads at +-6.15
    cx1, cy1 = 27.15, 6.8
    set_pad_xy(j1, "1", cx1 - PITCH / 2, cy1)
    set_pad_xy(j1, "2", cx1 + PITCH / 2, cy1)
    j1.SetPosition(pcbnew.VECTOR2I(MM(cx1), MM(cy1)))

    # J1102: 3 pads, center at (27.15, 71.0), pitch 12.3 => -12.3, 0, +12.3
    cx2, cy2 = 27.15, 71.0
    set_pad_xy(j2, "1", cx2 - PITCH, cy2)
    set_pad_xy(j2, "2", cx2, cy2)
    set_pad_xy(j2, "3", cx2 + PITCH, cy2)
    j2.SetPosition(pcbnew.VECTOR2I(MM(cx2), MM(cy2)))

    # Wire each pad into its net with a short stub + via to the pour.
    # J1101 pad1 (BATP_IN) -> down to F.Cu via, pad2 (BATN) -> down via.
    add_track(board, batp_in, pcbnew.F_Cu, (cx1 - PITCH/2, cy1), (cx1 - PITCH/2, cy1 + 5.0), STUB_W)
    add_via(board, batp_in, cx1 - PITCH/2, cy1 + 5.0, (pcbnew.F_Cu, pcbnew.In1_Cu))
    add_track(board, batn, pcbnew.F_Cu, (cx1 + PITCH/2, cy1), (cx1 + PITCH/2, cy1 + 5.0), STUB_W)
    add_via(board, batn, cx1 + PITCH/2, cy1 + 5.0, (pcbnew.F_Cu, pcbnew.B_Cu))

    # J1102 phases: stub down (toward inside) each into its pour layer.
    for net, x, lay in ((phA, cx2 - PITCH, pcbnew.In2_Cu),
                        (phB, cx2, pcbnew.In3_Cu),
                        (phC, cx2 + PITCH, pcbnew.In4_Cu)):
        add_track(board, net, pcbnew.F_Cu, (x, cy2), (x, cy2 - 5.0), STUB_W)
        add_via(board, net, x, cy2 - 5.0, (pcbnew.F_Cu, lay))

    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} J1101@12.3mm J1102@12.3mm pitch")


if __name__ == "__main__":
    main()
