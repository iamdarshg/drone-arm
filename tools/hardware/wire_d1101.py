"""Connect the SMD clamp diode D1101 into its pours via offset vias."""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.55
DRILL = 0.3
W = 2.5
# (pad, net, pour_layer, via_xy)
SITES = [
    ("1", "/M1_BATN", pcbnew.B_Cu, (50.74, 5.22)),
    ("2", "/M1_BATP", pcbnew.In1_Cu, (50.74, 14.77)),
]


def mm(v): return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    fp = board.FindFootprintByReference("D1101")
    for num, netname, layer, (vx, vy) in SITES:
        net = board.FindNet(netname)
        pad = [p_ for p_ in list(fp.Pads()) if p_.GetNumber() == num][0]
        pp = pad.GetPosition()
        px, py = mm(pp.x), mm(pp.y)
        # stub pad center -> via
        t = pcbnew.PCB_TRACK(board)
        t.SetNet(net); t.SetLayer(pcbnew.F_Cu); t.SetWidth(MM(W))
        t.SetStart(pcbnew.VECTOR2I(MM(px), MM(py)))
        t.SetEnd(pcbnew.VECTOR2I(MM(vx), MM(vy)))
        board.Add(t)
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pcbnew.VECTOR2I(MM(vx), MM(vy)))
        v.SetNetCode(net.GetNetCode()); v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetWidth(MM(VIA_DIA)); v.SetDrill(MM(DRILL)); v.SetLayerPair(pcbnew.F_Cu, layer)
        board.Add(v)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()

