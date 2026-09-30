"""Build robust 60 A copper transitions on both sides of Motor-1's bus fuse.

BATP_IN uses a broad In4.Cu pour from the plated battery lug to a 5 x 5
blind-via landing at the fuse input.  A local inner-layer knockout prevents
that transition from piercing the unrelated BATP plane on In1.Cu.  The fuse
output gets a separate 5 x 5 F.Cu-to-In1.Cu BATP array and solid F.Cu landing.
"""

import argparse
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM


def polygon(zone, points):
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in points:
        outline.Append(MM(x), MM(y))


def add_zone(board, net, layer, points):
    zone = pcbnew.ZONE(board)
    zone.SetNet(net)
    zone.SetLayer(layer)
    zone.SetLocalClearance(MM(0.3))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    polygon(zone, points)
    board.Add(zone)


def add_keepout(board, points, layers_to_clear):
    keepout = pcbnew.ZONE(board)
    keepout.SetIsKnockout(True)
    keepout.SetDoNotAllowCopperPour(True)
    keepout.SetDoNotAllowTracks(False)
    keepout.SetDoNotAllowVias(False)
    layer_set = pcbnew.LSET()
    for layer in layers_to_clear:
        layer_set.AddLayer(layer)
    keepout.SetLayerSet(layer_set)
    polygon(keepout, points)
    board.Add(keepout)


def add_array(board, net, xs, ys, bottom_layer):
    for x in xs:
        for y in ys:
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            via.SetNetCode(net.GetNetCode())
            via.SetViaType(pcbnew.VIATYPE_BLIND_BURIED)
            via.SetLayerPair(pcbnew.F_Cu, bottom_layer)
            via.SetWidth(MM(0.8))
            via.SetDrill(MM(0.4))
            board.Add(via)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    batp_in = board.FindNet("/Motor 1 power cell/M1_BATP_IN")
    batp = board.FindNet("/M1_BATP")
    if batp_in is None or batp is None:
        raise SystemExit("missing BATP_IN or BATP")

    # Replace the four small exact-pad fuse-output vias from the preceding
    # pass with one regular 25-via landing array.
    remove = []
    for item in board.GetTracks():
        if item.Type() != pcbnew.PCB_VIA_T or item.GetNetCode() != batp.GetNetCode():
            continue
        pos = item.GetPosition()
        x, y = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
        if 24.5 < x < 29.8 and 16.5 < y < 22.5:
            remove.append(item)
    for item in remove:
        board.Remove(item)

    # Fuse input: broad buried copper from J1101.1 to R1123.1, with an F.Cu
    # landing and a 25-via F.Cu-to-In4.Cu transition.
    input_landing = [(24.75, 9.45), (29.55, 9.45), (29.55, 14.25), (24.75, 14.25)]
    add_zone(board, batp_in, pcbnew.F_Cu, input_landing)
    add_zone(board, batp_in, pcbnew.In4_Cu,
             [(10.6, 0.5), (23.2, 0.5), (29.7, 8.6),
              (29.7, 15.0), (24.5, 15.0), (22.6, 12.9), (10.6, 12.9)])
    add_keepout(board,
                [(24.55, 9.25), (29.75, 9.25), (29.75, 14.45), (24.55, 14.45)],
                (pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu))
    xs = [25.35 + 0.9 * i for i in range(5)]
    ys = [10.1 + 0.9 * i for i in range(5)]
    add_array(board, batp_in, xs, ys, pcbnew.In4_Cu)

    # Fuse output: a compact 25-via F.Cu-to-In1.Cu landing.  It stops above
    # nearby sense passives and connects directly into the existing BATP pour.
    output_landing = [(24.75, 16.65), (29.55, 16.65), (29.55, 21.15), (24.75, 21.15)]
    add_zone(board, batp, pcbnew.F_Cu, output_landing)
    xs = [25.35 + 0.9 * i for i in range(5)]
    ys = [17.0 + 0.9 * i for i in range(5)]
    add_array(board, batp, xs, ys, pcbnew.In1_Cu)

    pcbnew.ZONE_FILLER(board).Fill(list(board.Zones()))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"removed_old_output_vias={len(remove)}")
    print("R1123.1 BATP_IN: +25 blind vias to In4.Cu and broad In4.Cu pour")
    print("R1123.2 BATP: +25 blind vias to In1.Cu and solid F.Cu landing")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
