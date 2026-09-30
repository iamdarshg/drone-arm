"""Route the ESC cell low-current signal plane between the poured power nets."""

import math
import sys
from pathlib import Path
import pcbnew


L_F = pcbnew.F_Cu
L_B = pcbnew.B_Cu
L_IN1 = pcbnew.In1_Cu
L_IN2 = pcbnew.In2_Cu
ALL_LAYERS = [L_F, L_B, L_IN1, L_IN2]
WIDTH = pcbnew.FromMM(0.3)
KEEPOUT = 0.15 + 0.30 + 0.05  # half-width + clearance + margin (mm)
POWER_NETS = {"/M1_BATN", "/M1_BATP", "/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C",
              "/Motor 1 power cell/M1_3V3I", "/Motor 1 power cell/M1_3V3A",
              "/Motor 1 power cell/M1_5VI", "/DGND"}


def mm(v): return pcbnew.ToMM(v)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ll))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


class Router:
    def __init__(self, board):
        self.board = board
        self.obst = {lay: [] for lay in ALL_LAYERS}
        for t in board.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T:
                vx, vy = mm(t.GetPosition().x), mm(t.GetPosition().y)
                for lay in ALL_LAYERS:
                    self.obst[lay].append((vx, vy, vx, vy))
            else:
                lay = t.GetLayer()
                if lay in self.obst:
                    self.obst[lay].append((mm(t.GetStart().x), mm(t.GetStart().y),
                                           mm(t.GetEnd().x), mm(t.GetEnd().y)))
        for fp in board.GetFootprints():
            for p in fp.Pads():
                for lay in (L_F, L_B):
                    if p.IsOnLayer(lay):
                        px, py = mm(p.GetPosition().x), mm(p.GetPosition().y)
                        self.obst[lay].append((px, py, px, py))

    def clear(self, x1, y1, x2, y2, layer):
        for ox1, oy1, ox2, oy2 in self.obst[layer]:
            d = seg_dist(ox1, oy1, x1, y1, x2, y2)
            if ox1 == ox2 and oy1 == oy2:
                if d < KEEPOUT + 0.30:
                    return False
            elif d < KEEPOUT:
                return False
        return True

    def add_track(self, x1, y1, x2, y2, layer, netcode):
        t = pcbnew.PCB_TRACK(self.board)
        t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
        t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
        t.SetWidth(WIDTH); t.SetLayer(layer); t.SetNetCode(netcode)
        self.board.Add(t)
        self.obst[layer].append((x1, y1, x2, y2))

    def add_via(self, x, y, netcode):
        v = pcbnew.PCB_VIA(self.board)
        v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        v.SetNetCode(netcode); v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetWidth(pcbnew.FromMM(0.6)); v.SetDrill(pcbnew.FromMM(0.3))
        v.SetLayerPair(L_F, L_B); self.board.Add(v)

    def route_pair(self, a, b, netcode, layer):
        ax, ay = a; bx, by = b
        for off in (0, 1.2, 2.2, -1.2, -2.2, 3.0, -3.0):
            cands = [
                [(ax, ay), (bx, ay), (bx, by)],
                [(ax, ay), (ax, by), (bx, by)],
                [(ax, ay), (ax + off, ay), (bx + off, ay), (bx, by)],
                [(ax, ay), (bx, ay + off), (bx + off, by), (bx, by)],
            ]
            for cand in cands:
                ok = True
                for (wx1, wy1), (wx2, wy2) in zip(cand, cand[1:]):
                    if abs(wx1-wx2) < 0.01 and abs(wy1-wy2) < 0.01:
                        continue
                    if not self.clear(wx1, wy1, wx2, wy2, layer):
                        ok = False; break
                if ok:
                    for (wx1, wy1), (wx2, wy2) in zip(cand, cand[1:]):
                        if abs(wx1-wx2) > 0.01 or abs(wy1-wy2) > 0.01:
                            self.add_track(wx1, wy1, wx2, wy2, layer, netcode)
                    return True
        return False


def main():
    board = pcbnew.LoadBoard(sys.argv[1])
    out = Path(sys.argv[2])
    router = Router(board)

    # Group pads by net.
    netcodes = {}
    for fp in board.GetFootprints():
        for p in fp.Pads():
            if p.GetNetCode() <= 0:
                continue
            px, py = mm(p.GetPosition().x), mm(p.GetPosition().y)
            netcodes.setdefault(p.GetNetCode(), []).append((px, py, fp.GetReference(), p.GetNumber()))

    handled = 0
    # Process small nets first (control signals), big power nets via stubs.
    for code, pads in sorted(netcodes.items(), key=lambda kv: len(kv[1])):
        net = board.FindNet(code)
        name = net.GetNetname() if net else str(code)
        pts = [(px, py) for px, py, _, _ in pads]
        # Chain nearest-neighbour: route each pad to the previous placed node.
        chain = []
        remaining = list(pads)
        cur = remaining.pop(0)
        chain.append(cur)
        while remaining:
            nxt = min(remaining, key=lambda q: math.hypot(q[0]-cur[0], q[1]-cur[1]))
            chain.append(nxt); cur = nxt; remaining.remove(nxt)
        connected = 0
        for (ax, ay, ar, an), (bx, by, br, bn) in zip(chain, chain[1:]):
            for layer in (L_F, L_B):
                if router.route_pair((ax, ay), (bx, by), code, layer):
                    router.add_via(ax, ay, code) if layer == L_B else None
                    connected += 1
                    break
        handled += connected
    pcbnew.SaveBoard(str(out), board)
    print(f"nets={len(netcodes)} connected_segments={handled} saved={out}")


if __name__ == "__main__":
    main()

