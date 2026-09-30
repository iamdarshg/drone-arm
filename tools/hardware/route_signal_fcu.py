"""Route short signal nets on F.Cu with true obstacle clearance."""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
W = 0.3
CLEAR = 0.3
KEEPOUT = W / 2 + CLEAR + 0.05  # half-width + clearance + margin


def mm(v): return pcbnew.ToMM(v)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ll))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    p.add_argument("--nets", type=str, default="", help="comma-separated net suffixes to route")
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    # Obstacles on F.Cu: other-net tracks, other-net F.Cu pads.
    import math as _m
    obst = []
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T and t.GetLayer() == pcbnew.F_Cu:
            s = t.GetStart(); e = t.GetEnd()
            obst.append((mm(s.x), mm(s.y), mm(e.x), mm(e.y), t.GetNet().GetNetname() if t.GetNet() else ""))
    for f in board.GetFootprints():
        for pad in f.Pads():
            if pad.IsOnLayer(pcbnew.F_Cu):
                pos = pad.GetPosition()
                # radius = half-diagonal of pad + clearance
                r = max(mm(pad.GetSizeX()), mm(pad.GetSizeY()))/2 + CLEAR
                obst.append((mm(pos.x), mm(pos.y), r, pad.GetNet().GetNetname() if pad.GetNet() else ""))

    targets = set()
    if args.nets:
        targets = {n.strip() for n in args.nets.split(",") if n.strip()}

    def net_target(name):
        if not targets:
            return True
        short = name.split("/")[-1]
        return any(t in short for t in targets)

    def clear(x1, y1, x2, y2, netname):
        for o in obst:
            if len(o) == 4:
                cx, cy, r, oname = o
                if oname == netname:
                    continue
                d2 = seg_dist(cx, cy, x1, y1, x2, y2)
                if d2 < r + W/2:
                    return False
            else:
                ox1, oy1, ox2, oy2, oname = o
                if oname == netname:
                    continue
                d2 = seg_dist(ox1, oy1, x1, y1, x2, y2)
                if d2 < KEEPOUT:
                    return False
        return True

    def add_track(x1, y1, x2, y2, net):
        t = pcbnew.PCB_TRACK(board)
        t.SetNet(net); t.SetLayer(pcbnew.F_Cu); t.SetWidth(MM(W))
        t.SetStart(pcbnew.VECTOR2I(MM(x1), MM(y1)))
        t.SetEnd(pcbnew.VECTOR2I(MM(x2), MM(y2)))
        board.Add(t)
        obst.append((x1, y1, x2, y2, net.GetNetname()))

    connected = 0
    routed_nets = 0
    for code, net in sorted(board.GetNetsByNetcode().items(), key=lambda kv: kv[0]):
        name = net.GetNetname()
        if not net_target(name):
            continue
        pads = []
        for f in board.GetFootprints():
            for pad in f.Pads():
                if pad.GetNetCode() == code and pad.IsOnLayer(pcbnew.F_Cu):
                    pos = pad.GetPosition()
                    pads.append((mm(pos.x), mm(pos.y), f.GetReference(), pad.GetNumber()))
        if len(pads) < 2:
            continue
        # chain nearest-neighbour, route each hop with L-shapes; skip if blocked
        remaining = list(pads)
        cur = remaining.pop(0)
        route_ok = True
        while remaining:
            nxt = min(remaining, key=lambda q: math.hypot(q[0]-cur[0], q[1]-cur[1]))
            ax, ay = cur[0], cur[1]; bx, by = nxt[0], nxt[1]
            done = False
            for cand in ([(ax, ay), (bx, ay), (bx, by)],
                         [(ax, ay), (ax, by), (bx, by)],
                         [(ax, ay), ((ax+bx)/2, ay), ((ax+bx)/2, by), (bx, by)],
                         [(ax, ay), (ax, (ay+by)/2), (bx, (ay+by)/2), (bx, by)]):
                ok = True
                for (wx1, wy1), (wx2, wy2) in zip(cand, cand[1:]):
                    if abs(wx1-wx2) < 0.01 and abs(wy1-wy2) < 0.01:
                        continue
                    if not clear(wx1, wy1, wx2, wy2, name):
                        ok = False; break
                if ok:
                    for (wx1, wy1), (wx2, wy2) in zip(cand, cand[1:]):
                        if abs(wx1-wx2) > 0.01 or abs(wy1-wy2) > 0.01:
                            add_track(wx1, wy1, wx2, wy2, net)
                    connected += 1
                    done = True
                    break
            if not done:
                route_ok = False
                break
            cur = nxt
            remaining.remove(nxt)
        if route_ok:
            routed_nets += 1

    pcbnew.SaveBoard(str(args.output), board)
    print(f"routed_nets={routed_nets} hops={connected} saved={args.output}")


if __name__ == "__main__":
    main()
