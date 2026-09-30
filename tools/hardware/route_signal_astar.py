"""Grid A* F.Cu router for the ESC signal plane with real pad/track clearance."""

import argparse
import heapq
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
W = 0.3
CLEAR = 0.3
GRID = 0.3


def mm(v): return pcbnew.ToMM(v)


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ll))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    p.add_argument("--nets", type=str, default="", help="comma-separated short names")
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    # Obstacles: (type, data). tracks: 5-tuple; pads: (cx,cy,r,name).
    obst = []
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T and t.GetLayer() == pcbnew.F_Cu:
            s = t.GetStart(); e = t.GetEnd()
            obst.append(("track", mm(s.x), mm(s.y), mm(e.x), mm(e.y),
                         t.GetNet().GetNetname() if t.GetNet() else ""))
    for f in board.GetFootprints():
        for pad in f.Pads():
            if pad.IsOnLayer(pcbnew.F_Cu):
                pos = pad.GetPosition()
                r = max(mm(pad.GetSizeX()), mm(pad.GetSizeY()))/2 + CLEAR
                obst.append(("pad", mm(pos.x), mm(pos.y), r,
                             pad.GetNet().GetNetname() if pad.GetNet() else ""))

    targets = {n.strip() for n in args.nets.split(",") if n.strip()} if args.nets else None

    def match(name):
        if not targets:
            return True
        short = name.split("/")[-1]
        return any(t in short for t in targets)

    def point_clear(x, y, netname):
        for o in obst:
            if o[0] == "pad":
                _, cx, cy, r, on = o
                if on == netname:
                    continue
                if math.hypot(cx - x, cy - y) < r + W/2:
                    return False
            else:
                _, ox1, oy1, ox2, oy2, on = o
                if on == netname:
                    continue
                if seg_dist(x, y, ox1, oy1, ox2, oy2) < W/2 + CLEAR + 0.02:
                    return False
        return True

    def seg_clear(x1, y1, x2, y2, netname):
        # sample points along segment at GRID
        dist = math.hypot(x2-x1, y2-y1)
        steps = max(2, int(dist/GRID)+1)
        for i in range(steps+1):
            t = i/steps
            if not point_clear(x1+(x2-x1)*t, y1+(y2-y1)*t, netname):
                return False
        return True

    def in_bounds(x, y):
        return 0.5 <= x <= 53.8 and 0.5 <= y <= 78.1

    def neighbors(x, y):
        for dx, dy in ((-GRID,0),(GRID,0),(0,-GRID),(0,GRID)):
            nx, ny = round(x+dx, 2), round(y+dy, 2)
            if in_bounds(nx, ny):
                yield nx, ny

    def astar(start, goal, netname):
        sx, sy = int(round(start[0]/GRID)), int(round(start[1]/GRID))
        gx, gy = int(round(goal[0]/GRID)), int(round(goal[1]/GRID))
        if not point_clear(sx*GRID, sy*GRID, netname):
            # nudge to nearest clear cell
            for ddx in (-1,0,1):
                for ddy in (-1,0,1):
                    if point_clear((sx+ddx)*GRID, (sy+ddy)*GRID, netname):
                        sx, sy = sx+ddx, sy+ddy
                        break
                else:
                    continue
                break
        openh = [(0.0, sx, sy)]
        came = {}
        gscore = {(sx, sy): 0.0}
        while openh:
            f, cx, cy = heapq.heappop(openh)
            if (cx, cy) == (gx, gy):
                path = [(cx, cy)]
                while (cx, cy) in came:
                    cx, cy = came[(cx, cy)]
                    path.append((cx, cy))
                return [(x*GRID, y*GRID) for x, y in reversed(path)]
            for dx, dy in ((-1,0),(1,0),(0,-1),(0,1)):
                nx, ny = cx+dx, cy+dy
                if not (0.5 <= nx*GRID <= 53.8 and 0.5 <= ny*GRID <= 78.1):
                    continue
                if not point_clear(nx*GRID, ny*GRID, netname):
                    continue
                ng = gscore[(cx, cy)] + GRID
                if ng < gscore.get((nx, ny), 1e9):
                    gscore[(nx, ny)] = ng
                    came[(nx, ny)] = (cx, cy)
                    h = math.hypot(gx-nx, gy-ny)
                    heapq.heappush(openh, (ng+h, nx, ny))
        return None

    def add_track(x1, y1, x2, y2, net):
        t = pcbnew.PCB_TRACK(board)
        t.SetNet(net); t.SetLayer(pcbnew.F_Cu); t.SetWidth(MM(W))
        t.SetStart(pcbnew.VECTOR2I(MM(x1), MM(y1)))
        t.SetEnd(pcbnew.VECTOR2I(MM(x2), MM(y2)))
        board.Add(t)
        obst.append(("track", x1, y1, x2, y2, net.GetNetname()))

    routed = 0
    total_hops = 0
    for code, net in sorted(board.GetNetsByNetcode().items(), key=lambda kv: kv[0]):
        name = net.GetNetname()
        if not match(name):
            continue
        pads = []
        for f in board.GetFootprints():
            for pad in f.Pads():
                if pad.GetNetCode() == code and pad.IsOnLayer(pcbnew.F_Cu):
                    pos = pad.GetPosition()
                    pads.append((mm(pos.x), mm(pos.y)))
        if len(pads) < 2:
            continue
        remaining = list(pads)
        cur = remaining.pop(0)
        ok = True
        while remaining:
            ordered = sorted(remaining, key=lambda q: math.hypot(q[0]-cur[0], q[1]-cur[1]))
            routed_hop = False
            for nxt in ordered:
                path = astar(cur, nxt, name)
                if path is not None:
                    for (ax, ay), (bx, by) in zip(path, path[1:]):
                        add_track(ax, ay, bx, by, net)
                    total_hops += 1
                    cur = nxt
                    remaining.remove(nxt)
                    routed_hop = True
                    break
            if not routed_hop:
                ok = False
                break
        if ok:
            routed += 1

    pcbnew.SaveBoard(str(args.output), board)
    print(f"routed_nets={routed} hops={total_hops} saved={args.output}")


if __name__ == "__main__":
    main()
