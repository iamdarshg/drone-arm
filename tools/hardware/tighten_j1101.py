"""Tighten J1101 to 12.3mm pitch; wire all power lug pads into their pours."""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.55
DRILL = 0.3
STUB_W = 3.0
# J1101: pads at (18.0, 30.3) => 12.3mm pitch, clear of C1105/R1112/D1101.
J1_PADS = [18.0, 30.3]


def mm(v): return pcbnew.ToMM(v)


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
    phA = board.FindNet("/M1_PHASE_A"); phB = board.FindNet("/M1_PHASE_B"); phC = board.FindNet("/M1_PHASE_C")

    j1 = board.FindFootprintByReference("J1101")
    j2 = board.FindFootprintByReference("J1102")
    cy1 = 6.8; cy2 = 71.0

    # J1101 -> 12.3mm pitch at x=18.0/30.3.
    set_pad_xy(j1, "1", J1_PADS[0], cy1)
    set_pad_xy(j1, "2", J1_PADS[1], cy1)
    j1.SetPosition(pcbnew.VECTOR2I(MM((J1_PADS[0]+J1_PADS[1])/2), MM(cy1)))

    # J1102 unchanged (physically can't tighten; U1102/C116x block it).
    # Just remember its pad centers: phase A/B/C from current layout.
    def padcenter(ref, num):
        fp = board.FindFootprintByReference(ref)
        for pp in list(fp.Pads()):
            if pp.GetNumber() == num:
                pos = pp.GetPosition()
                return mm(pos.x), mm(pos.y)
        return None, None

    # Wire each pad into its pour via a short stub + through via.
    # J1101 pad1 BATP_IN -> down; pad2 BATN -> down.
    add_track(board, batp_in, pcbnew.F_Cu, (J1_PADS[0], cy1), (J1_PADS[0], cy1+6.0), STUB_W)
    add_via(board, batp_in, J1_PADS[0], cy1+6.0, (pcbnew.F_Cu, pcbnew.In1_Cu))
    add_track(board, batn, pcbnew.F_Cu, (J1_PADS[1], cy1), (J1_PADS[1], cy1+6.0), STUB_W)
    add_via(board, batn, J1_PADS[1], cy1+6.0, (pcbnew.F_Cu, pcbnew.B_Cu))

    # J1102 phases: stub down (inside) into their pour layers.
    for net, num, lay in ((phA, "1", pcbnew.In2_Cu), (phB, "2", pcbnew.In3_Cu), (phC, "3", pcbnew.In4_Cu)):
        x, y = padcenter("J1102", num)
        if x is None:
            continue
        add_track(board, net, pcbnew.F_Cu, (x, cy2), (x, cy2-6.0), STUB_W)
        add_via(board, net, x, cy2-6.0, (pcbnew.F_Cu, lay))

    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} J1101=12.3mm J1102=<unchanged>")


if __name__ == "__main__":
    main()

