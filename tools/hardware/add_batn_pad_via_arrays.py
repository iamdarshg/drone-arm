"""Add DRC-safe BATN via arrays beneath the three Motor-1 shunts.

Each shunt output sits over its phase plane.  The prior single through-via was
the only F.Cu-to-B.Cu transition and broad via grids shorted through the phase
plane.  This implementation creates a local copper-pour knockout on all inner
layers, a solid BATN landing on F.Cu and B.Cu, and a 4 x 6 through-via array.
"""

import argparse
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM


def rectangle(zone, x0, y0, x1, y1):
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        outline.Append(MM(x), MM(y))


def add_batn_zone(board, net, layer, bounds):
    zone = pcbnew.ZONE(board)
    zone.SetNet(net)
    zone.SetLayer(layer)
    zone.SetLocalClearance(MM(0.3))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    rectangle(zone, *bounds)
    board.Add(zone)


def add_inner_keepout(board, bounds):
    keepout = pcbnew.ZONE(board)
    keepout.SetIsKnockout(True)
    keepout.SetDoNotAllowCopperPour(True)
    keepout.SetDoNotAllowTracks(False)
    keepout.SetDoNotAllowVias(False)
    layers = pcbnew.LSET()
    for layer in (pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu):
        layers.AddLayer(layer)
    keepout.SetLayerSet(layers)
    rectangle(keepout, *bounds)
    board.Add(keepout)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    net = board.FindNet("/M1_BATN")
    if net is None:
        raise SystemExit("missing /M1_BATN")

    shunts = ("R1120", "R1121", "R1122")
    total = 0
    for ref in shunts:
        fp = board.FindFootprintByReference(ref)
        pads = [pad for pad in fp.Pads()
                if pad.GetNumber() == "2" and pad.GetNetCode() == net.GetNetCode()]
        if len(pads) != 1:
            raise SystemExit(f"expected one BATN pad 2 on {ref}, got {len(pads)}")
        pos = pads[0].GetPosition()
        cx = pcbnew.ToMM(pos.x)
        cy = pcbnew.ToMM(pos.y)

        # The keepout extends 0.75 mm beyond the outer via centres: 0.4 mm
        # annulus radius plus the board's 0.3 mm copper clearance and margin.
        landing = (cx - 2.25, cy - 3.35, cx + 2.25, cy + 3.35)
        keepout = (cx - 2.15, cy - 3.10, cx + 2.15, cy + 3.10)
        add_inner_keepout(board, keepout)
        add_batn_zone(board, net, pcbnew.F_Cu, landing)
        add_batn_zone(board, net, pcbnew.B_Cu, landing)

        for dx in (-1.35, -0.45, 0.45, 1.35):
            for dy in (-2.25, -1.35, -0.45, 0.45, 1.35, 2.25):
                via = pcbnew.PCB_VIA(board)
                via.SetPosition(pcbnew.VECTOR2I(MM(cx + dx), MM(cy + dy)))
                via.SetNetCode(net.GetNetCode())
                via.SetViaType(pcbnew.VIATYPE_THROUGH)
                via.SetWidth(MM(0.8))
                via.SetDrill(MM(0.4))
                board.Add(via)
                total += 1
        print(f"{ref}.2: +24 BATN vias with inner-layer knockout")

    pcbnew.ZONE_FILLER(board).Fill(list(board.Zones()))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"total_added={total} saved={args.output}")


if __name__ == "__main__":
    main()
