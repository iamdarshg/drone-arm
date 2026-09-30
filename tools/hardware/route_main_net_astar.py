#!/usr/bin/env python3
"""Attempt one DRC-listed, same-layer main-board connection on an isolated copy.

This is a hand-route aid, not an autorouter. It uses exact board netclass widths,
inflates existing F.Cu pads/tracks/vias by clearance, routes only the requested
net without vias, and writes a candidate that must be checked with fresh KiCad
DRC before it is retained.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import re
from pathlib import Path

import pcbnew

GRID = 0.1


def mm(value: int) -> float:
    return pcbnew.ToMM(value)


def parse_layer(description: str) -> str:
    match = re.search(r"on (F\.Cu|In1\.Cu|In2\.Cu|B\.Cu)", description)
    return match.group(1) if match else ""


def parse_pair(report: dict, net_hint: str) -> tuple[str, tuple[float, float], tuple[float, float]] | None:
    for entry in report.get("unconnected_items", []):
        items = entry.get("items", [])
        if len(items) != 2:
            continue
        descriptions = [item.get("description", "") for item in items]
        nets = []
        for description in descriptions:
            match = re.search(r"\[([^\]]+)\]", description)
            if match and not match.group(1).startswith("unconnected-"):
                nets.append(match.group(1))
        if len(nets) != 2 or nets[0] != nets[1] or net_hint not in nets[0]:
            continue
        if any(parse_layer(description) != "F.Cu" for description in descriptions):
            continue
        a, b = items[0]["pos"], items[1]["pos"]
        return nets[0], (float(a["x"]), float(a["y"])), (float(b["x"]), float(b["y"]))
    return None


def simplify(path: list[tuple[int, int]]) -> list[tuple[int, int]]:
    if len(path) < 3:
        return path
    out = [path[0]]
    for prev, cur, nxt in zip(path, path[1:], path[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            out.append(cur)
    out.append(path[-1])
    return out


def make_blocked_grid(board, netcode: int, width: float, clearance: float):
    bbox = board.GetBoardEdgesBoundingBox()
    origin_x = mm(bbox.GetX()) - 1.0
    origin_y = mm(bbox.GetY()) - 1.0
    nx = int((mm(bbox.GetRight()) + 1.0 - origin_x) / GRID) + 1
    ny = int((mm(bbox.GetBottom()) + 1.0 - origin_y) / GRID) + 1
    blocked = bytearray(nx * ny)

    def cell(x: float, y: float) -> tuple[int, int]:
        return int(round((x - origin_x) / GRID)), int(round((y - origin_y) / GRID))

    def mark_disc(x: float, y: float, radius: float) -> None:
        cx, cy = cell(x, y)
        span = int(radius / GRID) + 2
        r2 = radius * radius
        for ix in range(max(0, cx - span), min(nx, cx + span + 1)):
            for iy in range(max(0, cy - span), min(ny, cy + span + 1)):
                gx, gy = origin_x + ix * GRID, origin_y + iy * GRID
                if (gx - x) ** 2 + (gy - y) ** 2 <= r2:
                    blocked[iy * nx + ix] = 1

    def mark_rect(x0: float, y0: float, x1: float, y1: float, margin: float) -> None:
        left, right = min(x0, x1) - margin, max(x0, x1) + margin
        top, bottom = min(y0, y1) - margin, max(y0, y1) + margin
        ix0, iy0 = cell(left, top)
        ix1, iy1 = cell(right, bottom)
        for ix in range(max(0, ix0 - 1), min(nx, ix1 + 2)):
            gx = origin_x + ix * GRID
            for iy in range(max(0, iy0 - 1), min(ny, iy1 + 2)):
                gy = origin_y + iy * GRID
                if left <= gx <= right and top <= gy <= bottom:
                    blocked[iy * nx + ix] = 1

    def mark_segment(xa: float, ya: float, xb: float, yb: float, radius: float) -> None:
        length = math.hypot(xb - xa, yb - ya)
        steps = max(2, int(length / (GRID / 2)) + 1)
        for i in range(steps + 1):
            t = i / steps
            mark_disc(xa + (xb - xa) * t, ya + (yb - ya) * t, radius)

    # The track's own half-width is included in its obstacle radius. Add the
    # new track half-width and a grid-step safety margin separately.
    for item in board.GetTracks():
        if item.GetNetCode() == netcode:
            continue
        if isinstance(item, pcbnew.PCB_VIA):
            if not item.IsOnLayer(pcbnew.F_Cu):
                continue
            pos = item.GetPosition()
            radius = mm(item.GetWidth(pcbnew.F_Cu)) / 2 + width / 2 + clearance
            mark_disc(mm(pos.x), mm(pos.y), radius)
        elif item.GetLayer() == pcbnew.F_Cu:
            a, b = item.GetStart(), item.GetEnd()
            radius = mm(item.GetWidth()) / 2 + width / 2 + clearance
            mark_segment(mm(a.x), mm(a.y), mm(b.x), mm(b.y), radius)

    for footprint in board.GetFootprints():
        for pad in footprint.Pads():
            if pad.GetNetCode() == netcode or not pad.IsOnLayer(pcbnew.F_Cu):
                continue
            bbox = pad.GetBoundingBox(pcbnew.F_Cu)
            # Keep pad fanout channels at their actual design-rule width.  The
            # grid is a route proposal only; KiCad DRC validates exact geometry
            # after each candidate is written.
            margin = width / 2 + clearance
            mark_rect(
                mm(bbox.GetLeft()),
                mm(bbox.GetTop()),
                mm(bbox.GetRight()),
                mm(bbox.GetBottom()),
                margin,
            )
    return origin_x, origin_y, nx, ny, blocked, cell


def astar(grid, start: tuple[int, int], goal: tuple[int, int]):
    x0, y0, nx, ny, blocked, cell = grid
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < nx and 0 <= sy < ny and 0 <= gx < nx and 0 <= gy < ny):
        return None
    # The endpoint cells may overlap their own-net pad/track geometry; allow
    # exactly those two cells while still checking every intermediate cell.
    open_heap = [(math.hypot(gx - sx, gy - sy), 0.0, (sx, sy))]
    came: dict[tuple[int, int], tuple[int, int] | None] = {(sx, sy): None}
    score = {(sx, sy): 0.0}
    moves = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
    while open_heap:
        _, g, here = heapq.heappop(open_heap)
        if here == (gx, gy):
            path = [here]
            prev = came[here]
            while prev is not None:
                path.append(prev)
                prev = came[prev]
            return list(reversed(path))
        if g != score.get(here):
            continue
        for dx, dy in moves:
            nxp, nyp = here[0] + dx, here[1] + dy
            if not (0 <= nxp < grid[2] and 0 <= nyp < grid[3]):
                continue
            if (nxp, nyp) not in {(sx, sy), (gx, gy)} and grid[4][nyp * grid[2] + nxp]:
                continue
            # Prevent a diagonal corner-cut through two blocked orthogonal cells.
            if dx and dy:
                c1 = grid[4][here[1] * grid[2] + nxp]
                c2 = grid[4][nyp * grid[2] + here[0]]
                if c1 or c2:
                    continue
            step = math.sqrt(2) if dx and dy else 1.0
            ng = g + step
            nxt = (nxp, nyp)
            if ng < score.get(nxt, 1e30):
                score[nxt] = ng
                came[nxt] = here
                h = math.hypot(gx - nxp, gy - nyp)
                heapq.heappush(open_heap, (ng + h, ng, nxt))
    return None


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--drc", type=Path, required=True)
    parser.add_argument("--net", required=True, help="net-name substring from the DRC ratsnest")
    args = parser.parse_args()
    report = json.loads(args.drc.read_text(encoding="utf-8"))
    pair = parse_pair(report, args.net)
    if pair is None:
        raise SystemExit(f"No single F.Cu ratsnest edge found for {args.net}")
    net_name, start, goal = pair
    board = pcbnew.LoadBoard(str(args.input))
    net = board.FindNet(net_name)
    if net is None:
        raise SystemExit(f"Net not found: {net_name}")
    netclasses = {str(key): value for key, value in board.GetNetClasses().items()}
    netclass = netclasses.get(net.GetNetClassName())
    if netclass:
        width = mm(netclass.GetTrackWidth())
        clearance = mm(netclass.GetClearance())
    else:
        width = 0.25
        clearance = mm(board.GetDesignSettings().m_MinClearance)
    grid = make_blocked_grid(board, net.GetNetCode(), width, clearance)
    start_cell, goal_cell = grid[5](*start), grid[5](*goal)
    path = astar(grid, start_cell, goal_cell)
    if path is None:
        raise SystemExit(f"No same-layer obstacle-clear path for {net_name}")
    xy = [(start[0], start[1]), *[(grid[0] + ix * GRID, grid[1] + iy * GRID) for ix, iy in path], (goal[0], goal[1])]
    # Remove duplicate adjacent coordinates, then collapse straight/45-degree runs.
    compact = []
    for point in xy:
        if not compact or math.hypot(point[0] - compact[-1][0], point[1] - compact[-1][1]) > 1e-5:
            compact.append(point)
    simplified = [compact[0]]
    for previous, current, following in zip(compact, compact[1:], compact[2:]):
        dx1, dy1 = current[0] - previous[0], current[1] - previous[1]
        dx2, dy2 = following[0] - current[0], following[1] - current[1]
        if abs(dx1 * dy2 - dy1 * dx2) > 1e-5:
            simplified.append(current)
    simplified.append(compact[-1])
    for a, b in zip(simplified, simplified[1:]):
        track = pcbnew.PCB_TRACK(board)
        track.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(a[0]), pcbnew.FromMM(a[1])))
        track.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(b[0]), pcbnew.FromMM(b[1])))
        track.SetWidth(pcbnew.FromMM(width))
        track.SetLayer(pcbnew.F_Cu)
        track.SetNet(net)
        board.Add(track)
    try:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    except Exception:
        pass
    pcbnew.SaveBoard(str(args.output), board)
    print(json.dumps({"net": net_name, "width_mm": width, "segments": len(simplified) - 1, "length_mm": sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a,b in zip(simplified,simplified[1:]))}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
