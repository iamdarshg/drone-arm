#!/usr/bin/env python3
"""Finish residual main-board ratsnest edges with a fine-grid multi-layer A*.

FreeRouting handles the bulk route.  This deterministic pass joins only the
connections still reported unconnected by KiCad DRC.  It routes on F.Cu,
In2.Cu, and B.Cu, drops a through via on every layer change, uses exact board
netclass width/clearance, inflates every foreign pad/track/via by the required
copper gap, ignores copper zones (KiCad refills them around new copper), and
writes a candidate that must be validated with fresh KiCad DRC.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import pcbnew


GRID = 0.1
SAFETY = 0.03
VIA_DIAMETER_MM = 0.6
VIA_DRILL_MM = 0.3
LAYERS = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)
LAYER_INDEX = {layer: index for index, layer in enumerate(LAYERS)}
LAYER_NAME = {
    pcbnew.F_Cu: "F.Cu",
    pcbnew.In1_Cu: "In1.Cu",
    pcbnew.In2_Cu: "In2.Cu",
    pcbnew.B_Cu: "B.Cu",
}
NET_RE = re.compile(r"\[([^\]]+)\]")
LAYER_RE = re.compile(r"on (F\.Cu|In1\.Cu|In2\.Cu|B\.Cu)")


def to_mm(value: int) -> float:
    return pcbnew.ToMM(value)


def item_net(description: str) -> str | None:
    match = NET_RE.search(description)
    if not match:
        return None
    name = match.group(1)
    return None if name.startswith("unconnected-") else name


def item_layer(description: str) -> int | None:
    match = LAYER_RE.search(description)
    if not match:
        return None
    for layer, name in LAYER_NAME.items():
        if name == match.group(1):
            return layer
    return None


class Obstacles:
    def __init__(self, board: pcbnew.BOARD) -> None:
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.nx = 0
        self.ny = 0
        self.nets: list[dict[tuple[int, int], set[int]]] = [
            defaultdict(set) for _ in LAYERS
        ]
        bbox = board.GetBoardEdgesBoundingBox()
        self.origin_x = to_mm(bbox.GetX()) - 1.0
        self.origin_y = to_mm(bbox.GetY()) - 1.0
        self.nx = int((to_mm(bbox.GetRight()) + 1.0 - self.origin_x) / GRID) + 1
        self.ny = int((to_mm(bbox.GetBottom()) + 1.0 - self.origin_y) / GRID) + 1

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return (
            int(round((x - self.origin_x) / GRID)),
            int(round((y - self.origin_y) / GRID)),
        )

    def _point(self, ix: int, iy: int) -> tuple[float, float]:
        return self.origin_x + ix * GRID, self.origin_y + iy * GRID

    def mark_disc(self, layer_index: int, x: float, y: float, radius: float, net: int) -> None:
        cx, cy = self.cell(x, y)
        span = int(radius / GRID) + 2
        r2 = radius * radius
        target = self.nets[layer_index]
        for ix in range(cx - span, cx + span + 1):
            if not (0 <= ix < self.nx):
                continue
            for iy in range(cy - span, cy + span + 1):
                if not (0 <= iy < self.ny):
                    continue
                gx, gy = self._point(ix, iy)
                if (gx - x) ** 2 + (gy - y) ** 2 <= r2:
                    target[(ix, iy)].add(net)

    def mark_segment(self, layer_index: int, a, b, radius: float, net: int) -> None:
        xa, ya = to_mm(a.x), to_mm(a.y)
        xb, yb = to_mm(b.x), to_mm(b.y)
        length = math.hypot(xb - xa, yb - ya)
        steps = max(2, int(length / (GRID / 2)) + 1)
        for index in range(steps + 1):
            ratio = index / steps
            self.mark_disc(
                layer_index,
                xa + (xb - xa) * ratio,
                ya + (yb - ya) * ratio,
                radius,
                net,
            )

    def mark_rect(self, layer_index: int, x0: float, y0: float, x1: float, y1: float, margin: float, net: int) -> None:
        left, right = min(x0, x1) - margin, max(x0, x1) + margin
        top, bottom = min(y0, y1) - margin, max(y0, y1) + margin
        ix0, iy0 = self.cell(left, top)
        ix1, iy1 = self.cell(right, bottom)
        target = self.nets[layer_index]
        for ix in range(ix0 - 1, ix1 + 2):
            if not (0 <= ix < self.nx):
                continue
            gx = self._point(ix, 0)[0]
            if not (left <= gx <= right):
                continue
            for iy in range(iy0 - 1, iy1 + 2):
                if not (0 <= iy < self.ny):
                    continue
                gy = self._point(0, iy)[1]
                if top <= gy <= bottom:
                    target[(ix, iy)].add(net)

    def occupied(self, ix: int, iy: int, layer_index: int, net: int) -> bool:
        cell_nets = self.nets[layer_index].get((ix, iy))
        return bool(cell_nets and any(code != net for code in cell_nets))


def obstacle_radius(width: float, clearance: float) -> float:
    return width / 2 + clearance + SAFETY


def seed_board(board: pcbnew.BOARD, obstacles: Obstacles) -> None:
    for item in board.GetTracks():
        net = item.GetNetCode()
        if isinstance(item, pcbnew.PCB_VIA):
            radius = to_mm(item.GetWidth(pcbnew.F_Cu)) / 2 + SAFETY
            pos = item.GetPosition()
            x, y = to_mm(pos.x), to_mm(pos.y)
            for index in range(len(LAYERS)):
                obstacles.mark_disc(index, x, y, radius, net)
            continue
        layer_index = LAYER_INDEX.get(item.GetLayer())
        if layer_index is None:
            continue
        obstacles.mark_segment(
            layer_index, item.GetStart(), item.GetEnd(), to_mm(item.GetWidth()) / 2 + SAFETY, net
        )
    for footprint in board.GetFootprints():
        for pad in footprint.Pads():
            net = pad.GetNetCode()
            for index, layer in enumerate(LAYERS):
                if not pad.IsOnLayer(layer):
                    continue
                bbox = pad.GetBoundingBox(layer)
                obstacles.mark_rect(
                    index,
                    to_mm(bbox.GetLeft()),
                    to_mm(bbox.GetTop()),
                    to_mm(bbox.GetRight()),
                    to_mm(bbox.GetBottom()),
                    SAFETY,
                    net,
                )


def find_path(obstacles: Obstacles, start, goal, net: int, start_layer: int, goal_layer: int, width: float, clearance: float):
    margin_mm = 200.0
    wx0 = int((min(start[0], goal[0]) - margin_mm - obstacles.origin_x) / GRID)
    wy0 = int((min(start[1], goal[1]) - margin_mm - obstacles.origin_y) / GRID)
    wx1 = int((max(start[0], goal[0]) + margin_mm - obstacles.origin_x) / GRID) + 2
    wy1 = int((max(start[1], goal[1]) + margin_mm - obstacles.origin_y) / GRID) + 2
    wx0 = max(wx0, 0)
    wy0 = max(wy0, 0)
    wx1 = min(wx1, obstacles.nx)
    wy1 = min(wy1, obstacles.ny)

    def passable(ix: int, iy: int, layer_index: int, need_via: bool) -> bool:
        if not (wx0 <= ix < wx1 and wy0 <= iy < wy1):
            return False
        if obstacles.occupied(ix, iy, layer_index, net):
            return False
        if need_via:
            # A via occupies a disc; check the surrounding cells on the via layers.
            span = int((VIA_DIAMETER_MM / 2 + clearance) / GRID) + 1
            for lx in range(ix - span, ix + span + 1):
                if not (0 <= lx < obstacles.nx):
                    continue
                for ly in range(iy - span, iy + span + 1):
                    if not (0 <= ly < obstacles.ny):
                        continue
                    gx = obstacles.origin_x + lx * GRID
                    gy = obstacles.origin_y + ly * GRID
                    px = obstacles.origin_x + ix * GRID
                    py = obstacles.origin_y + iy * GRID
                    if math.hypot(gx - px, gy - py) > VIA_DIAMETER_MM / 2 + clearance:
                        continue
                    for index in range(len(LAYERS)):
                        if obstacles.occupied(lx, ly, index, net):
                            return False
        return True

    start_state = (start[0], start[1], start_layer)
    goal_xy = (goal[0], goal[1])
    heap = [(0.0, 0.0, start_state)]
    came = {start_state: None}
    score = {start_state: 0.0}
    moves = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
    final = None
    while heap:
        _, cost, state = heapq.heappop(heap)
        ix, iy, layer_index = state
        if (ix, iy) == goal_xy and layer_index == goal_layer:
            final = state
            break
        if cost != score.get(state):
            continue
        for dx, dy in moves:
            nx, ny = ix + dx, iy + dy
            if not passable(nx, ny, layer_index, False):
                continue
            if dx and dy:
                if obstacles.occupied(ix + dx, iy, layer_index, net) or obstacles.occupied(ix, iy + dy, layer_index, net):
                    continue
            step = math.sqrt(2) if dx and dy else 1.0
            nxt = (nx, ny, layer_index)
            ng = cost + step
            if ng < score.get(nxt, math.inf):
                score[nxt] = ng
                came[nxt] = state
                h = math.hypot(goal_xy[0] - nx, goal_xy[1] - ny)
                heapq.heappush(heap, (ng + h, ng, nxt))
        if passable(ix, iy, layer_index, True):
            for other in range(len(LAYERS)):
                if other == layer_index:
                    continue
                nxt = (ix, iy, other)
                ng = cost + 14.0 + 3.0 * abs(other - layer_index)
                if ng < score.get(nxt, math.inf):
                    score[nxt] = ng
                    came[nxt] = state
                    h = math.hypot(goal_xy[0] - ix, goal_xy[1] - iy)
                    heapq.heappush(heap, (ng + h, ng, nxt))
    if final is None:
        return None
    path = []
    state = final
    while state is not None:
        path.append(state)
        state = came[state]
    path.reverse()
    return path


def simplify(path):
    if len(path) <= 2:
        return path
    result = [path[0]]
    for index in range(1, len(path) - 1):
        prev, cur, nxt = path[index - 1], path[index], path[index + 1]
        if prev[2] != cur[2] or nxt[2] != cur[2]:
            result.append(cur)
            continue
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            result.append(cur)
    result.append(path[-1])
    return result


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--drc", type=Path, required=True)
    parser.add_argument("--nets", default="", help="optional comma-separated net-name substrings")
    args = parser.parse_args()

    report = json.loads(args.drc.read_text(encoding="utf-8"))
    filters = [value.strip().casefold() for value in args.nets.split(",") if value.strip()]

    board = pcbnew.LoadBoard(str(args.input))
    obstacles = Obstacles(board)
    seed_board(board, obstacles)

    netclasses = {str(key): value for key, value in board.GetNetClasses().items()}

    edges = []
    for entry in report.get("unconnected_items", []):
        items = entry.get("items", [])
        if len(items) != 2:
            continue
        net_name = item_net(items[0].get("description", "")) or item_net(items[1].get("description", ""))
        if not net_name:
            continue
        if filters and not any(token in net_name.casefold() for token in filters):
            continue
        a, b = items[0], items[1]
        distance = math.hypot(
            float(b["pos"]["x"]) - float(a["pos"]["x"]),
            float(b["pos"]["y"]) - float(a["pos"]["y"]),
        )
        edges.append((distance, net_name, a, b))
    edges.sort(key=lambda value: value[0])

    routed = []
    failed = []
    for _, net_name, a, b in edges:
        net = board.FindNet(net_name)
        if net is None:
            failed.append({"net": net_name, "reason": "net missing"})
            continue
        netclass = netclasses.get(net.GetNetClassName())
        if netclass:
            width = to_mm(netclass.GetTrackWidth())
            clearance = to_mm(netclass.GetClearance())
        else:
            width = 0.25
            clearance = to_mm(board.GetDesignSettings().m_MinClearance)
        start = (float(a["pos"]["x"]), float(a["pos"]["y"]))
        goal = (float(b["pos"]["x"]), float(b["pos"]["y"]))
        start_layer = item_layer(a.get("description", "")) or pcbnew.F_Cu
        goal_layer = item_layer(b.get("description", "")) or pcbnew.F_Cu
        if start_layer not in LAYER_INDEX:
            start_layer = pcbnew.F_Cu
        if goal_layer not in LAYER_INDEX:
            goal_layer = pcbnew.F_Cu
        start_cell = obstacles.cell(*start)
        goal_cell = obstacles.cell(*goal)
        path = find_path(
            obstacles, start_cell, goal_cell, net.GetNetCode(),
            LAYER_INDEX[start_layer], LAYER_INDEX[goal_layer], width, clearance,
        )
        if path is None:
            failed.append({"net": net_name, "reason": "no path"})
            continue
        path = simplify(path)
        points = []
        for index, (ix, iy, layer_index) in enumerate(path):
            if index == 0:
                points.append((start[0], start[1], layer_index))
            elif index == len(path) - 1:
                points.append((goal[0], goal[1], layer_index))
            else:
                points.append((obstacles.origin_x + ix * GRID, obstacles.origin_y + iy * GRID, layer_index))
        via_count = 0
        segment_count = 0
        for index in range(len(points) - 1):
            (x1, y1, l1), (x2, y2, l2) = points[index], points[index + 1]
            if l1 != l2:
                via = pcbnew.PCB_VIA(board)
                via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
                via.SetWidth(pcbnew.FromMM(VIA_DIAMETER_MM))
                via.SetDrill(pcbnew.FromMM(VIA_DRILL_MM))
                via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
                via.SetNet(net)
                board.Add(via)
                via_count += 1
                radius = VIA_DIAMETER_MM / 2 + SAFETY
                for layer_index in range(len(LAYERS)):
                    obstacles.mark_disc(layer_index, x1, y1, radius, net.GetNetCode())
                continue
            track = pcbnew.PCB_TRACK(board)
            track.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
            track.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
            track.SetWidth(pcbnew.FromMM(width))
            track.SetLayer(LAYERS[l1])
            track.SetNet(net)
            board.Add(track)
            segment_count += 1
            obstacles.mark_segment(
                l1,
                pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)),
                pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)),
                width / 2 + clearance + SAFETY,
                net.GetNetCode(),
            )
        routed.append({"net": net_name, "segments": segment_count, "vias": via_count})

    try:
        pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    except Exception:
        pass
    pcbnew.SaveBoard(str(args.output), board)
    print(json.dumps({"routed": routed, "failed": failed, "output": str(args.output)}, indent=2))
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
