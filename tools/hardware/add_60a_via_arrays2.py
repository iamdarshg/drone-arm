"""Add dense 60A via arrays under high-current big pads (MOSFET, fuse, shunt)."""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.7
DRILL = 0.3
PITCH = 1.2


def mm(v): return pcbnew.ToMM(v)


def target_specs():
    return [
        ('R1123', '1', '/Motor 1 power cell/M1_BATP_IN', pcbnew.In1_Cu),
        ('R1123', '2', '/M1_BATP', pcbnew.In1_Cu),
        ('Q1101', '9', '/M1_BATP', pcbnew.In1_Cu),
        ('Q1102', '9', '/M1_PHASE_A', pcbnew.In2_Cu),
        ('Q1103', '9', '/M1_BATP', pcbnew.In1_Cu),
        ('Q1104', '9', '/M1_PHASE_B', pcbnew.In3_Cu),
        ('Q1105', '9', '/M1_BATP', pcbnew.In1_Cu),
        ('Q1106', '9', '/M1_PHASE_C', pcbnew.In4_Cu),
        ('R1120', '2', '/M1_BATN', pcbnew.B_Cu),
        ('R1121', '2', '/M1_BATN', pcbnew.B_Cu),
        ('R1122', '2', '/M1_BATN', pcbnew.B_Cu),
    ]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('input', type=Path); p.add_argument('output', type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    specs = target_specs()
    target_pads = []
    for spec in specs:
        ref, padnum, netname, layer = spec
        fp = board.FindFootprintByReference(ref)
        net = board.FindNet(netname)
        pads = [pp for pp in list(fp.Pads()) if pp.GetNumber() == padnum and pp.GetNetCode() == net.GetNetCode()]
        if not pads:
            continue
        pad = max(pads, key=lambda pp: mm(pp.GetSizeX())*mm(pp.GetSizeY()))
        target_pads.append((ref, pad, netname, layer))

    obst = []
    for f in board.GetFootprints():
        for pad in f.Pads():
            if not pad.IsOnLayer(pcbnew.F_Cu):
                continue
            target_refs = {ref for ref, _, _, _ in target_pads}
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
    for ref, pad, netname, layer in target_pads:
        net = board.FindNet(netname)
        pos = pad.GetPosition()
        px, py = mm(pos.x), mm(pos.y)
        pw, ph = mm(pad.GetSizeX()), mm(pad.GetSizeY())
        n = 0
        xs = []
        x = px - pw/2 + 0.6
        while x <= px + pw/2 - 0.6:
            xs.append(x); x += PITCH
        ys = []
        y = py - ph/2 + 0.6
        while y <= py + ph/2 - 0.6:
            ys.append(y); y += PITCH
        for j, gy in enumerate(ys):
            for i, gx in enumerate(xs):
                ox = gx + (PITCH/2 if (i % 2) else 0)
                if not clear(ox, gy):
                    continue
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(pcbnew.VECTOR2I(MM(ox), MM(gy)))
                v.SetNetCode(net.GetNetCode())
                v.SetViaType(pcbnew.VIATYPE_THROUGH)
                v.SetWidth(MM(VIA_DIA)); v.SetDrill(MM(DRILL))
                v.SetLayerPair(pcbnew.F_Cu, layer)
                board.Add(v)
                obst.append((ox, gy, 0.65))
                n += 1
        added += n
        print(f'{ref}.{pad.GetNumber()} {netname}: +{n} vias')

    zones = list(board.Zones())
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(zones)
    pcbnew.SaveBoard(str(args.output), board)
    print(f'total_added={added} saved={args.output}')


if __name__ == '__main__':
    main()
