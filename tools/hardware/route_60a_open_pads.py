"""Route the three genuinely-open 60A pads: D1101 (BATN+BATP) and J1101.2 (BATN)."""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
W = 3.0  # power track width (mm)


def mm(v):
    return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    batp = board.FindNet("/M1_BATP")
    batn = board.FindNet("/M1_BATN")

    def add_track(net, layer, a, b):
        t = pcbnew.PCB_TRACK(board)
        t.SetNet(net)
        t.SetLayer(layer)
        t.SetWidth(MM(W))
        t.SetStart(pcbnew.VECTOR2I(MM(a[0]), MM(a[1])))
        t.SetEnd(pcbnew.VECTOR2I(MM(b[0]), MM(b[1])))
        board.Add(t)

    def padxy(ref, num):
        fp = board.FindFootprintByReference(ref)
        pad = [pp for pp in fp.Pads() if pp.GetNumber() == num][0]
        pos = pad.GetPosition()
        return mm(pos.x), mm(pos.y)

    # J1101.2 BATN: stub down/right to the BATN pour on B.Cu. Route on F.Cu to a
    # via, then the via carries to B.Cu pour. Place via just off the pad hole.
    jx, jy = padxy("J1101", "2")
    via1 = (jx + 4.0, jy + 0.0)
    add_track(batn, pcbnew.F_Cu, (jx, jy), via1)
    v1 = pcbnew.PCB_VIA(board)
    v1.SetPosition(pcbnew.VECTOR2I(MM(via1[0]), MM(via1[1])))
    v1.SetNetCode(batn.GetNetCode()); v1.SetViaType(pcbnew.VIATYPE_THROUGH)
    v1.SetWidth(MM(0.6)); v1.SetDrill(MM(0.3)); v1.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    board.Add(v1)

    # D1101.1 BATN: stub to the same BATN via/copper (top-right area).
    dx, dy = padxy("D1101", "1")
    add_track(batn, pcbnew.F_Cu, (dx, dy), (dx + 3.0, dy))
    v2 = pcbnew.PCB_VIA(board)
    v2.SetPosition(pcbnew.VECTOR2I(MM(dx + 3.0), MM(dy)))
    v2.SetNetCode(batn.GetNetCode()); v2.SetViaType(pcbnew.VIATYPE_THROUGH)
    v2.SetWidth(MM(0.6)); v2.SetDrill(MM(0.3)); v2.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    board.Add(v2)

    # D1101.2 BATP: route down to the BATN-adjacent BATP pour on In1.
    dx2, dy2 = padxy("D1101", "2")
    add_track(batp, pcbnew.F_Cu, (dx2, dy2), (dx2, dy2 + 3.0))
    v3 = pcbnew.PCB_VIA(board)
    v3.SetPosition(pcbnew.VECTOR2I(MM(dx2), MM(dy2 + 3.0)))
    v3.SetNetCode(batp.GetNetCode()); v3.SetViaType(pcbnew.VIATYPE_THROUGH)
    v3.SetWidth(MM(0.6)); v3.SetDrill(MM(0.3)); v3.SetLayerPair(pcbnew.F_Cu, pcbnew.In1_Cu)
    board.Add(v3)

    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()

