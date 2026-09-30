#!/usr/bin/env python3
"""Pre-route the six independent ESC load-current paths with copper corridors.

This deliberately does not claim a 60 A thermal rating.  It encodes the Rev-B
power topology so a general-purpose autorouter cannot replace the load paths
with ordinary signal traces.  Each cell remains electrically independent.
"""

from __future__ import annotations

import argparse
import heapq
import json
import math
import re
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM
POWER_CLEARANCE_MM = 0.30
PENDING_CORRIDORS: list[tuple[str, int, tuple[float, float], tuple[float, float], float]] = []


def find_net(board: pcbnew.BOARD, name: str) -> pcbnew.NETINFO_ITEM:
    net = board.FindNet(name)
    if net is None:
        raise KeyError(f"missing required net {name}")
    return net


def footprint(board: pcbnew.BOARD, reference: str) -> pcbnew.FOOTPRINT:
    item = board.FindFootprintByReference(reference)
    if item is None:
        raise KeyError(f"missing required footprint {reference}")
    return item


def pads(board: pcbnew.BOARD, reference: str, number: str) -> list[pcbnew.PAD]:
    result = [pad for pad in footprint(board, reference).Pads() if pad.GetNumber() == number]
    if not result:
        raise KeyError(f"missing pad {reference}.{number}")
    return result


def pad_center(board: pcbnew.BOARD, reference: str, number: str) -> tuple[float, float]:
    selected = pads(board, reference, number)
    return (
        sum(pcbnew.ToMM(pad.GetPosition().x) for pad in selected) / len(selected),
        sum(pcbnew.ToMM(pad.GetPosition().y) for pad in selected) / len(selected),
    )


def add_corridor(
    board: pcbnew.BOARD,
    net_name: str,
    layer: int,
    start: tuple[float, float],
    end: tuple[float, float],
    width_mm: float,
) -> None:
    PENDING_CORRIDORS.append((net_name, layer, start, end, width_mm))


def add_track_segment(
    board: pcbnew.BOARD,
    net: pcbnew.NETINFO_ITEM,
    layer: int,
    start: tuple[float, float],
    end: tuple[float, float],
    width_mm: float,
) -> None:
    track = pcbnew.PCB_TRACK(board)
    track.SetStart(pcbnew.VECTOR2I(MM(start[0]), MM(start[1])))
    track.SetEnd(pcbnew.VECTOR2I(MM(end[0]), MM(end[1])))
    track.SetWidth(MM(width_mm))
    track.SetLayer(layer)
    track.SetNet(net)
    board.Add(track)


def point_segment_distance(
    point: tuple[float, float], start: tuple[float, float], end: tuple[float, float]
) -> float:
    dx, dy = end[0] - start[0], end[1] - start[1]
    if dx == 0 and dy == 0:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    t = max(0.0, min(1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / (dx * dx + dy * dy)))
    nearest = (start[0] + t * dx, start[1] + t * dy)
    return math.hypot(point[0] - nearest[0], point[1] - nearest[1])


def route_corridor(
    board: pcbnew.BOARD,
    net_name: str,
    layer: int,
    start: tuple[float, float],
    end: tuple[float, float],
    requested_width: float,
) -> float:
    net = find_net(board, net_name)
    step = 1.0
    for width_mm in (requested_width, requested_width - 1.0, requested_width - 2.0, 4.0):
        width_mm = max(4.0, width_mm)
        radius = width_mm / 2 + POWER_CLEARANCE_MM
        circles: list[tuple[float, float, float]] = []
        for item in board.GetTracks():
            if not isinstance(item, pcbnew.PCB_VIA) or item.GetNetCode() == net.GetNetCode():
                continue
            pos = item.GetPosition()
            circles.append((
                pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y),
                radius + pcbnew.ToMM(item.GetWidth(layer)) / 2,
            ))
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                if pad.GetAttribute() != pcbnew.PAD_ATTRIB_PTH or pad.GetNetCode() == net.GetNetCode():
                    continue
                pos, size = pad.GetPosition(), pad.GetSize()
                circles.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), radius + max(pcbnew.ToMM(size.x), pcbnew.ToMM(size.y)) / 2))

        def blocked(node: tuple[int, int]) -> bool:
            x, y = node[0] * step, node[1] * step
            if x < radius or y < radius or x > 165.0 - radius or y > 165.0 - radius:
                return True
            return any((x - ox) ** 2 + (y - oy) ** 2 < clearance ** 2 for ox, oy, clearance in circles)

        source = (round(start[0] / step), round(start[1] / step))
        target = (round(end[0] / step), round(end[1] / step))
        queue = [(0.0, 0.0, source)]
        previous: dict[tuple[int, int], tuple[int, int] | None] = {source: None}
        cost = {source: 0.0}
        found = False
        while queue:
            _, current_cost, current = heapq.heappop(queue)
            if current == target:
                found = True
                break
            if current_cost != cost[current]:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                neighbor = (current[0] + dx, current[1] + dy)
                if neighbor != target and neighbor != source and blocked(neighbor):
                    continue
                move = math.sqrt(2.0) if dx and dy else 1.0
                candidate = current_cost + move
                if candidate < cost.get(neighbor, float("inf")):
                    cost[neighbor] = candidate
                    previous[neighbor] = current
                    heuristic = math.hypot(neighbor[0] - target[0], neighbor[1] - target[1])
                    heapq.heappush(queue, (candidate + heuristic, candidate, neighbor))
        if not found:
            continue
        nodes = []
        cursor: tuple[int, int] | None = target
        while cursor is not None:
            nodes.append(cursor)
            cursor = previous[cursor]
        nodes.reverse()
        points = [start]
        direction = None
        for a, b in zip(nodes, nodes[1:]):
            new_direction = (b[0] - a[0], b[1] - a[1])
            if direction is not None and new_direction != direction:
                points.append((a[0] * step, a[1] * step))
            direction = new_direction
        points.append(end)
        for a, b in zip(points, points[1:]):
            add_track_segment(board, net, layer, a, b, width_mm)
        return width_mm
    raise RuntimeError(f"no legal >=4 mm corridor for {net_name} from {start} to {end}")


def route_pending_corridors(board: pcbnew.BOARD) -> list[float]:
    widths = []
    for net_name, layer, start, end, width_mm in PENDING_CORRIDORS:
        widths.append(route_corridor(board, net_name, layer, start, end, width_mm))
    return widths


def via_exists(board: pcbnew.BOARD, net_code: int, position: pcbnew.VECTOR2I) -> bool:
    return any(
        isinstance(item, pcbnew.PCB_VIA)
        and item.GetNetCode() == net_code
        and item.GetPosition() == position
        for item in board.GetTracks()
    )


def add_via(
    board: pcbnew.BOARD,
    net: pcbnew.NETINFO_ITEM,
    x_mm: float,
    y_mm: float,
    diameter_mm: float,
    drill_mm: float,
) -> bool:
    position = pcbnew.VECTOR2I(MM(x_mm), MM(y_mm))
    if via_exists(board, net.GetNetCode(), position):
        return False
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(position)
    via.SetWidth(MM(diameter_mm))
    via.SetDrill(MM(drill_mm))
    via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    via.SetNet(net)
    board.Add(via)
    return True


def stitch_pad(board: pcbnew.BOARD, reference: str, number: str) -> int:
    count = 0
    for pad in pads(board, reference, number):
        net = pad.GetNet()
        size_x, size_y = pcbnew.ToMM(pad.GetSize().x), pcbnew.ToMM(pad.GetSize().y)
        cx, cy = pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y)
        if size_x >= 4.0 and size_y >= 4.0:
            nx = max(2, int((size_x - 1.2) // 2.0) + 1)
            ny = max(2, int((size_y - 1.2) // 2.0) + 1)
            for ix in range(nx):
                for iy in range(ny):
                    x = cx + (ix - (nx - 1) / 2) * 2.0
                    y = cy + (iy - (ny - 1) / 2) * 2.0
                    count += add_via(board, net, x, y, 0.9, 0.4)
        elif size_x >= 2.0 and size_y >= 4.0:
            long_axis_y = size_y >= size_x
            for offset in (-1.8, -0.6, 0.6, 1.8):
                x, y = (cx, cy + offset) if long_axis_y else (cx + offset, cy)
                count += add_via(board, net, x, y, 0.8, 0.35)
        elif min(size_x, size_y) >= 0.75:
            count += add_via(board, net, cx, cy, 0.7, 0.3)
    return count


def route_cell(board: pcbnew.BOARD, motor: int) -> dict[str, int]:
    base = 1000 + motor * 100
    lug_in, lug_motor = f"J{base + 1}", f"J{base + 2}"
    bus_shunt = f"R{base + 23}"
    phase_shunts = {phase: f"R{base + 20 + index}" for index, phase in enumerate("ABC")}
    high_fets = {phase: f"Q{base + 1 + 2 * index}" for index, phase in enumerate("ABC")}
    low_fets = {phase: f"Q{base + 2 + 2 * index}" for index, phase in enumerate("ABC")}
    prefix = f"/Motor {motor} power cell/M{motor}_"
    short = f"/M{motor}_"
    tracks_before, vias = len(board.GetTracks()), 0

    # Fused cell input through the bus-current shunt.
    add_corridor(board, prefix + "BATP_IN", pcbnew.In1_Cu,
                 pad_center(board, lug_in, "1"), pad_center(board, bus_shunt, "1"), 8.0)
    vias += stitch_pad(board, bus_shunt, "1")

    # Local positive bus to all three high-side drain landings.
    bus_origin = pad_center(board, bus_shunt, "2")
    vias += stitch_pad(board, bus_shunt, "2")
    for phase in "ABC":
        add_corridor(board, short + "BATP", pcbnew.In1_Cu, bus_origin,
                     pad_center(board, high_fets[phase], "9"), 8.0)
        vias += stitch_pad(board, high_fets[phase], "9")

    # Three switch nodes: high-side source -> low-side drain -> motor lug.
    phase_layers = {"A": pcbnew.In2_Cu, "B": pcbnew.In3_Cu, "C": pcbnew.In4_Cu}
    for index, phase in enumerate("ABC", start=1):
        phase_net = short + f"PHASE_{phase}"
        high_source = pad_center(board, high_fets[phase], "1")
        low_drain = pad_center(board, low_fets[phase], "9")
        motor_pad = pad_center(board, lug_motor, str(index))
        add_corridor(board, phase_net, phase_layers[phase], high_source, low_drain, 7.0)
        add_corridor(board, phase_net, phase_layers[phase], low_drain, motor_pad, 7.0)
        vias += stitch_pad(board, high_fets[phase], "1")
        vias += stitch_pad(board, low_fets[phase], "9")

    # Low-side source paths to the three phase shunts.
    for phase in "ABC":
        source_net = prefix + f"SH{phase}_I"
        add_corridor(board, source_net, phase_layers[phase],
                     pad_center(board, low_fets[phase], "1"),
                     pad_center(board, phase_shunts[phase], "1"), 6.0)
        vias += stitch_pad(board, low_fets[phase], "1")
        vias += stitch_pad(board, phase_shunts[phase], "1")

    # Cell-local return uses the 4 oz B.Cu face.
    return_origin = pad_center(board, lug_in, "2")
    for phase in "ABC":
        endpoint = pad_center(board, phase_shunts[phase], "2")
        add_corridor(board, short + "BATN", pcbnew.B_Cu, return_origin, endpoint, 9.0)
        vias += stitch_pad(board, phase_shunts[phase], "2")

    return {"vias": vias}


def snapshot_footprints(board: pcbnew.BOARD) -> dict[str, tuple[int, int, int, int]]:
    return {
        fp.GetReference(): (
            fp.GetPosition().x,
            fp.GetPosition().y,
            fp.GetOrientation().AsTenthsOfADegree(),
            fp.GetLayer(),
        )
        for fp in board.GetFootprints()
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.source))
    before = snapshot_footprints(board)
    results = {f"motor_{motor}": route_cell(board, motor) for motor in range(1, 7)}
    routed_widths = route_pending_corridors(board)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    check = pcbnew.LoadBoard(str(args.output))
    changed = sum(snapshot_footprints(check).get(ref) != value for ref, value in before.items())
    report = {
        "source": str(args.source),
        "output": str(args.output),
        "footprints": len(check.GetFootprints()),
        "footprint_transforms_changed": changed,
        "zones": len(check.Zones()),
        "wide_tracks": sum(
            isinstance(item, pcbnew.PCB_TRACK) and not isinstance(item, pcbnew.PCB_VIA)
            for item in check.GetTracks()
        ),
        "vias": sum(isinstance(item, pcbnew.PCB_VIA) for item in check.GetTracks()),
        "minimum_corridor_width_mm": min(routed_widths),
        "cells": results,
    }
    print(json.dumps(report, indent=2))
    return 1 if args.check and (
        changed or report["zones"] != 0 or report["wide_tracks"] < 96 or report["vias"] < 400
        or report["minimum_corridor_width_mm"] < 4.0
    ) else 0


if __name__ == "__main__":
    raise SystemExit(main())
