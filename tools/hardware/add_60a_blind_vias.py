"""Add layer-selective high-current via arrays under the large power pads.

The source board deliberately places each phase pour in a separate, laterally
disjoint inner-layer column.  Through vias are not usable here: BATP vias would
intersect the phase planes and phase vias would intersect the BATN plane.  Each
array therefore terminates on the net's own copper layer.

BATN is intentionally excluded.  Its shunt pads sit inside the phase columns,
so their return transition needs a separate inter-column via corridor rather
than vias punched directly through the pads.
"""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.8
DRILL = 0.4
PITCH = 1.0


def mm(v): return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('input', type=Path); p.add_argument('output', type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    jobs = [
        ('Q1101', '9', '/M1_BATP', pcbnew.In1_Cu, 9.0, 29.0),
        ('Q1102', '9', '/M1_PHASE_A', pcbnew.In2_Cu, 9.0, 45.5),
        ('Q1103', '9', '/M1_BATP', pcbnew.In1_Cu, 27.15, 29.0),
        ('Q1104', '9', '/M1_PHASE_B', pcbnew.In3_Cu, 27.15, 45.5),
        ('Q1105', '9', '/M1_BATP', pcbnew.In1_Cu, 45.3, 29.0),
        ('Q1106', '9', '/M1_PHASE_C', pcbnew.In4_Cu, 45.3, 45.5),
        ('R1123', '2', '/M1_BATP', pcbnew.In1_Cu, 27.15, 19.52),
    ]

    target_refs = {ref for ref, _, _, _, _, _ in jobs}
    obst = []
    for f in board.GetFootprints():
        for pad in f.Pads():
            if not pad.IsOnLayer(pcbnew.F_Cu):
                continue
            if f.GetReference() in target_refs:
                continue
            pos = pad.GetPosition()
            r = max(mm(pad.GetSizeX()), mm(pad.GetSizeY()))/2 + 0.3
            obst.append((mm(pos.x), mm(pos.y), r))
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            pos = t.GetPosition()
            obst.append((mm(pos.x), mm(pos.y), 0.65))
        elif t.GetLayer() == pcbnew.F_Cu:
            s = t.GetStart(); e = t.GetEnd()
            obst.append(((mm(s.x)+mm(e.x))/2, (mm(s.y)+mm(e.y))/2, mm(t.GetWidth())/2 + 0.3))

    def clear(x, y):
        if x < 1 or x > 53 or y < 1 or y > 77:
            return False
        for ox, oy, r in obst:
            if math.hypot(ox - x, oy - y) < r:
                return False
        return True

    added = 0
    for ref, num, netname, layer, px, py in jobs:
        net = board.FindNet(netname)
        if net is None:
            continue
        fp = board.FindFootprintByReference(ref)
        pad = [pp for pp in list(fp.Pads()) if pp.GetNumber() == num and pp.GetNetCode() == net.GetNetCode()]
        if not pad:
            continue
        pad = max(pad, key=lambda pp: mm(pp.GetSizeX())*mm(pp.GetSizeY()))
        ppos = pad.GetPosition()
        px, py = mm(ppos.x), mm(ppos.y)  # always use the big pad's actual center
        pw, ph = mm(pad.GetSizeX()), mm(pad.GetSizeY())
        n = 0
        xs = []; x = px - pw/2 + 0.6
        while x <= px + pw/2 - 0.6:
            xs.append(x); x += PITCH
        ys = []; y = py - ph/2 + 0.6
        while y <= py + ph/2 - 0.6:
            ys.append(y); y += PITCH

        # The MOSFET exposed pads are custom polygons with cut-outs for the
        # source/gate fingers.  A bounding-box-only test can put a via on a
        # neighbouring pad.  Require the complete via annulus (plus a small
        # registration margin) to lie inside the actual copper pad shape.
        def annulus_inside_pad(x, y):
            radius = VIA_DIA / 2 + 0.05
            samples = [(x, y)]
            for k in range(16):
                angle = 2 * math.pi * k / 16
                samples.append((x + radius * math.cos(angle),
                                y + radius * math.sin(angle)))
            return all(pad.HitTest(pcbnew.VECTOR2I(MM(sx), MM(sy)))
                       for sx, sy in samples)

        for j, gy in enumerate(ys):
            for i, gx in enumerate(xs):
                ox = gx + (PITCH/2 if (i % 2) else 0)
                if not annulus_inside_pad(ox, gy) or not clear(ox, gy):
                    continue
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(pcbnew.VECTOR2I(MM(ox), MM(gy)))
                v.SetNetCode(net.GetNetCode())
                v.SetViaType(pcbnew.VIATYPE_BLIND_BURIED)
                v.SetWidth(MM(VIA_DIA)); v.SetDrill(MM(DRILL))
                v.SetLayerPair(pcbnew.F_Cu, layer)
                board.Add(v)
                obst.append((ox, gy, 0.65))
                n += 1
        added += n
        print(f'{ref}.{num} {netname}: +{n} blind/buried vias F~>{layer}')

    zones = list(board.Zones())
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(zones)
    pcbnew.SaveBoard(str(args.output), board)
    print(f'total_added={added} saved={args.output}')


if __name__ == '__main__':
    main()
