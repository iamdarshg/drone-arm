#!/usr/bin/env python3
"""Improve the one-sided ESC placement using collision and connectivity costs."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random
import sys

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from front_place_esc import MM, Rect, body_bbox_mm, intersects, pad_bbox_mm
from prepare_quilter_upload import schematic_groups


MARGIN = 0.20
BINS = [
    Rect(0.5, 0.5, 49.0, 74.0), Rect(50.5, 0.5, 49.0, 74.0),
    Rect(100.5, 0.5, 49.0, 74.0), Rect(0.5, 75.5, 49.0, 74.0),
    Rect(50.5, 75.5, 49.0, 74.0), Rect(100.5, 75.5, 49.0, 74.0),
]


def courtyard_bbox(board: pcbnew.BOARD, footprint: pcbnew.FOOTPRINT) -> Rect:
    boxes = [
        item.GetBoundingBox() for item in footprint.GraphicalItems()
        if board.GetLayerName(item.GetLayer()) == "F.Courtyard"
    ]
    if not boxes:
        return body_bbox_mm(board, footprint)
    left = min(box.GetX() for box in boxes) / MM
    top = min(box.GetY() for box in boxes) / MM
    right = max(box.GetRight() for box in boxes) / MM
    bottom = max(box.GetBottom() for box in boxes) / MM
    return Rect(left, top, right - left, bottom - top)


def expanded(rect: Rect, margin: float) -> Rect:
    return Rect(rect.x - margin, rect.y - margin, rect.w + 2 * margin, rect.h + 2 * margin)


def move_to_box_origin(footprint: pcbnew.FOOTPRINT, box: Rect, x: float, y: float) -> None:
    position = footprint.GetPosition()
    footprint.SetPosition(pcbnew.VECTOR2I(
        position.x + round((x - box.x) * MM), position.y + round((y - box.y) * MM)
    ))


def center(footprint: pcbnew.FOOTPRINT) -> tuple[float, float]:
    p = footprint.GetPosition()
    return p.x / MM, p.y / MM


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("board", type=Path)
    parser.add_argument("--netlist", type=Path, required=True)
    parser.add_argument("--passes", type=int, default=8)
    parser.add_argument("--samples", type=int, default=160)
    args = parser.parse_args()

    random.seed(4119)
    board = pcbnew.LoadBoard(str(args.board))
    groups, _ = schematic_groups(args.netlist)
    footprints = list(board.GetFootprints())
    by_ref = {item.GetReference(): item for item in footprints}
    courtyard_boxes = {item.GetReference(): courtyard_bbox(board, item) for item in footprints}
    pad_boxes = {item.GetReference(): expanded(pad_bbox_mm(item), MARGIN) for item in footprints}
    centers = {item.GetReference(): center(item) for item in footprints}

    allocations: dict[str, int] = {}
    for footprint in footprints:
        group = groups[footprint.GetReference()]
        if group.startswith("motor_"):
            allocations[footprint.GetReference()] = int(group.removeprefix("motor_")) - 1
        else:
            x, y = center(footprint)
            allocations[footprint.GetReference()] = min(2, int(x // 50)) + (3 if y >= 75 else 0)

    net_members: dict[int, set[str]] = {}
    for footprint in footprints:
        for pad in footprint.Pads():
            code = pad.GetNetCode()
            if code > 0:
                net_members.setdefault(code, set()).add(footprint.GetReference())
    neighbors: dict[str, set[str]] = {ref: set() for ref in by_ref}
    for members in net_members.values():
        if 1 < len(members) <= 10:
            for ref in members:
                neighbors[ref].update(members - {ref})

    def overlap_count(target: pcbnew.FOOTPRINT) -> int:
        reference = target.GetReference()
        box = courtyard_boxes[reference]
        return sum(
            intersects(box, other_box)
            for other_ref, other_box in courtyard_boxes.items() if other_ref != reference
        )

    def signal_length(target: pcbnew.FOOTPRINT) -> float:
        reference = target.GetReference()
        x, y = centers[reference]
        return sum(math.hypot(x - centers[r][0], y - centers[r][1]) for r in neighbors[reference])

    def pad_collision(target: pcbnew.FOOTPRINT) -> bool:
        reference = target.GetReference()
        box = pad_boxes[reference]
        return any(
            intersects(box, other_box)
            for other_ref, other_box in pad_boxes.items() if other_ref != reference
        )

    before = sum(overlap_count(item) for item in footprints) // 2
    print(f"initial_aabb_courtyard_overlaps={before}")
    for pass_index in range(args.passes):
        moved = 0
        ordered = sorted(footprints, key=overlap_count, reverse=True)
        for footprint in ordered:
            reference = footprint.GetReference()
            old_pos = footprint.GetPosition()
            old_overlap = overlap_count(footprint)
            old_length = signal_length(footprint)
            if old_overlap == 0:
                continue
            bounds = BINS[allocations[reference]]
            shape = courtyard_boxes[reference]
            if shape.w > bounds.w or shape.h > bounds.h:
                shape = body_bbox_mm(board, footprint)
            old_courtyard = courtyard_boxes[reference]
            old_pad = pad_boxes[reference]
            old_center = centers[reference]
            best = (old_overlap, old_length, old_pos, old_courtyard, old_pad, old_center)
            for _ in range(args.samples):
                x = random.uniform(bounds.x, max(bounds.x, bounds.right - shape.w))
                y = random.uniform(bounds.y, max(bounds.y, bounds.bottom - shape.h))
                dx, dy = x - old_courtyard.x, y - old_courtyard.y
                courtyard_boxes[reference] = Rect(x, y, old_courtyard.w, old_courtyard.h)
                pad_boxes[reference] = Rect(old_pad.x + dx, old_pad.y + dy, old_pad.w, old_pad.h)
                centers[reference] = (old_center[0] + dx, old_center[1] + dy)
                if pad_collision(footprint):
                    continue
                candidate = (
                    overlap_count(footprint), signal_length(footprint),
                    pcbnew.VECTOR2I(old_pos.x + round(dx * MM), old_pos.y + round(dy * MM)),
                    courtyard_boxes[reference], pad_boxes[reference], centers[reference],
                )
                if candidate[:2] < best[:2]:
                    best = candidate
            footprint.SetPosition(best[2])
            courtyard_boxes[reference], pad_boxes[reference], centers[reference] = best[3:]
            if best[2] != old_pos:
                moved += 1
        total = sum(overlap_count(item) for item in footprints) // 2
        print(f"pass={pass_index + 1} moved={moved} aabb_courtyard_overlaps={total}")
        if moved == 0:
            break

    pcbnew.SaveBoard(str(args.board), board)


if __name__ == "__main__":
    main()
