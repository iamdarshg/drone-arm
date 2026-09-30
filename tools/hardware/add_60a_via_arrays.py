"""Add dense via arrays in the 60A leg bands to bridge F.Cu -> pour."""

import argparse
import math
from collections import Counter
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
VIA_DIA = 0.7
DRILL = 0.35
PITCH = 1.2
# Free F.Cu band per net (where the pour is below and pads/tracks allow vias).
BANDS = [
    ("/M1_PHASE_A", pcbnew.In2_Cu, (4.0, 15.0, 34.0, 50.0)),
    ("/M1_PHASE_B", pcbnew.In3_Cu, (22.0, 33.0, 34.0, 50.0)),
    ("/M1_PHASE_C", pcbnew.In4_Cu, (40.0, 51.0, 34.0, 50.0)),
]


def mm(v):
    return pcbnew.ToMM(v)


def build_obstacles(board):
    obst = []
    for f in board.GetFootprints():
        for p in f.Pads():
            if p.IsOnLayer(pcbnew.F_Cu):
                pos = p.GetPosition()
                r = math.hypot(mm(p.GetSizeX())/2, mm(p.GetSizeY())/2) + 0.3
                obst.append((mm(pos.x), mm(pos.y), r))
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T and t.GetLayer() == pcbnew.F_Cu:
            s = t.GetStart(); e = t.GetEnd()
            obst.append(((mm(s.x)+mm(e.x))/2, (mm(s.y)+mm(e.y))/2, mm(t.GetWidth())/2 + 0.3))
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            pos = t.GetPosition()
            obst.append((mm(pos.x), mm(pos.y), 0.7))
    return obst


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    obst = build_obstacles(board)
    existing = set()
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            pos = t.GetPosition()
            existing.add((round(mm(pos.x), 2), round(mm(pos.y), 2)))

    for netname, layer, (x0, x1, y0, y1) in BANDS:
        net = board.FindNet(netname)
        added = 0
        x = x0
        while x <= x1 + 1e-9:
            y = y0
            while y <= y1 + 1e-9:
                clear = True
                for ox, oy, r in obst:
                    if math.hypot(ox - x, oy - y) < r:
                        clear = False
                        break
                if clear and (round(x, 2), round(y, 2)) not in existing:
                    v = pcbnew.PCB_VIA(board)
                    v.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
                    v.SetNetCode(net.GetNetCode())
                    v.SetViaType(pcbnew.VIATYPE_THROUGH)
                    v.SetWidth(MM(VIA_DIA)); v.SetDrill(MM(DRILL))
                    v.SetLayerPair(pcbnew.F_Cu, layer)
                    board.Add(v)
                    existing.add((round(x, 2), round(y, 2)))
                    added += 1
                y += PITCH
            x += PITCH
        print(f"{netname}: added {added} vias")

    pcbnew.SaveBoard(str(args.output), board)
    # capacity report
    board = pcbnew.LoadBoard(str(args.output))
    counts = Counter(); amps = Counter()
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            n = t.GetNet(); nm = n.GetNetname() if n else ""
            if nm in ("/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C"):
                d = mm(t.GetDrill())
                counts[nm] += 1
                amps[nm] += 1.1 if d < 0.41 else 1.5
    for nm in ("/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C"):
        print(f"  {nm}: count={counts[nm]} est_amp={round(amps[nm],1)}")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
