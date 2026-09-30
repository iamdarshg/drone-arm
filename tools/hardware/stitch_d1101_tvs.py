"""Add robust copper transitions to the top-right D1101 SM8S51A clamp.

D1101 is across BATP/BATN and originally had one via per terminal.  BATN
through-vias need a local inner-layer knockout because the BATP plane occupies
In1.Cu beneath the device.  BATP uses short F.Cu-to-In1.Cu blind vias.
"""

import argparse
import math
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM
VIA_DIAMETER = 0.8
VIA_DRILL = 0.4


def rectangle(zone, x0, y0, x1, y1):
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        outline.Append(MM(x), MM(y))


def annulus_inside(pad, x, y):
    radius = VIA_DIAMETER / 2 + 0.05
    points = [(x, y)]
    for i in range(16):
        angle = 2 * math.pi * i / 16
        points.append((x + radius * math.cos(angle),
                       y + radius * math.sin(angle)))
    return all(pad.HitTest(pcbnew.VECTOR2I(MM(px), MM(py)))
               for px, py in points)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    fp = board.FindFootprintByReference("D1101")
    if fp is None or fp.GetValue() != "SM8S51A":
        raise SystemExit("D1101 SM8S51A not found")

    pads = {pad.GetNumber(): pad for pad in fp.Pads()}
    batn_pad = pads["1"]
    batp_pad = pads["2"]

    # Remove the two original single-via transitions beneath D1101 so they do
    # not collide with the regular arrays.
    remove = []
    for item in board.GetTracks():
        if item.Type() != pcbnew.PCB_VIA_T:
            continue
        pos = item.GetPosition()
        x, y = pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)
        if 44.0 < x < 53.5 and ((1.0 < y < 9.7) or (13.0 < y < 16.6)):
            if item.GetNetname() in ("/M1_BATN", "/M1_BATP"):
                remove.append(item)
    for item in remove:
        board.Remove(item)
    removed = len(remove)

    # Knock only copper pours out of the inner stack beneath the BATN via
    # field.  Tracks and the new vias themselves remain allowed.
    keepout = pcbnew.ZONE(board)
    keepout.SetIsKnockout(True)
    keepout.SetDoNotAllowCopperPour(True)
    keepout.SetDoNotAllowTracks(False)
    keepout.SetDoNotAllowVias(False)
    layers = pcbnew.LSET()
    for layer in (pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.In3_Cu, pcbnew.In4_Cu):
        layers.AddLayer(layer)
    keepout.SetLayerSet(layers)
    rectangle(keepout, 44.45, 0.95, 52.95, 9.50)
    board.Add(keepout)

    batn = board.FindNet("/M1_BATN")
    batp = board.FindNet("/M1_BATP")
    added_batn = 0
    for x in (45.2, 46.2, 47.2, 48.2, 49.2, 50.2, 51.2, 52.2):
        for y in (1.7, 2.7, 3.7, 4.7, 5.7, 6.7, 7.7, 8.7):
            if not annulus_inside(batn_pad, x, y):
                continue
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            via.SetNetCode(batn.GetNetCode())
            via.SetViaType(pcbnew.VIATYPE_THROUGH)
            via.SetWidth(MM(VIA_DIAMETER))
            via.SetDrill(MM(VIA_DRILL))
            board.Add(via)
            added_batn += 1

    added_batp = 0
    for x in (46.2, 47.2, 48.2, 49.2, 50.2, 51.2, 52.2):
        for y in (14.0, 15.0):
            if not annulus_inside(batp_pad, x, y):
                continue
            via = pcbnew.PCB_VIA(board)
            via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
            via.SetNetCode(batp.GetNetCode())
            via.SetViaType(pcbnew.VIATYPE_BLIND_BURIED)
            via.SetLayerPair(pcbnew.F_Cu, pcbnew.In1_Cu)
            via.SetWidth(MM(VIA_DIAMETER))
            via.SetDrill(MM(VIA_DRILL))
            board.Add(via)
            added_batp += 1

    pcbnew.ZONE_FILLER(board).Fill(list(board.Zones()))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"removed_original_vias={removed}")
    print(f"D1101.1 BATN added={added_batn} through vias")
    print(f"D1101.2 BATP added={added_batp} blind vias F.Cu->In1.Cu")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
