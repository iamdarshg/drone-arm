"""Route the three Motor-1 shunt returns to safe BATN via corridors.

The phase planes occupy x=2..16.5, 20..34.5, and 38..52.5 on the
interior layers.  Through-vias directly under the shunt pads therefore cut
through a foreign phase plane.  This script builds solid F.Cu/B.Cu BATN
islands from each shunt output to one of the 3.5 mm inter-column gaps and
places a 3 x 7 bank of 0.8/0.4 mm through-vias there.
"""

import argparse
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM
VIA_DIAMETER_MM = 0.8
VIA_DRILL_MM = 0.4


def add_zone(board, net, layer, points):
    zone = pcbnew.ZONE(board)
    zone.SetNet(net)
    zone.SetLayer(layer)
    zone.SetLocalClearance(MM(0.3))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in points:
        outline.Append(MM(x), MM(y))
    board.Add(zone)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    net = board.FindNet("/M1_BATN")
    if net is None:
        raise SystemExit("missing /M1_BATN")

    # A and C use a direct horizontal island.  B drops to the lower part of
    # the left corridor so every phase gets its own 21-via transition bank.
    islands = [
        {
            "name": "R1120/A",
            "outline": [(7.2, 59.0), (19.7, 59.0), (19.7, 66.8), (7.2, 66.8)],
            "xs": [17.25, 18.25, 19.25],
            "ys": [60.2 + i for i in range(7)],
        },
        {
            "name": "R1121/B",
            "outline": [
                (25.4, 59.0), (28.9, 59.0), (28.9, 75.4),
                (16.8, 75.4), (16.8, 67.4), (25.4, 67.4),
            ],
            "xs": [17.25, 18.25, 19.25],
            "ys": [68.2 + i for i in range(7)],
        },
        {
            "name": "R1122/C",
            "outline": [(34.8, 59.0), (47.2, 59.0), (47.2, 66.8), (34.8, 66.8)],
            "xs": [35.25, 36.25, 37.25],
            "ys": [60.2 + i for i in range(7)],
        },
    ]

    added = 0
    for island in islands:
        for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
            add_zone(board, net, layer, island["outline"])
        for x in island["xs"]:
            for y in island["ys"]:
                via = pcbnew.PCB_VIA(board)
                via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
                via.SetNetCode(net.GetNetCode())
                via.SetViaType(pcbnew.VIATYPE_THROUGH)
                via.SetWidth(MM(VIA_DIAMETER_MM))
                via.SetDrill(MM(VIA_DRILL_MM))
                board.Add(via)
                added += 1
        print(f'{island["name"]}: 21 BATN corridor vias')

    pcbnew.ZONE_FILLER(board).Fill(list(board.Zones()))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"total_added={added} saved={args.output}")


if __name__ == "__main__":
    main()
