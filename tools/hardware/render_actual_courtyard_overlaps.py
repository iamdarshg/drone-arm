#!/usr/bin/env python3
"""Render KiCad-reported courtyard overlaps using actual F.Cu and F.CrtYd geometry."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import pcbnew
from PIL import Image, ImageDraw, ImageFont


MM = pcbnew.ToMM


def box_mm(item):
    box = item.GetBoundingBox()
    return (MM(box.GetX()), MM(box.GetY()), MM(box.GetRight()), MM(box.GetBottom()))


def courtyard_segments(fp):
    return [
        ((MM(item.GetStart().x), MM(item.GetStart().y)),
         (MM(item.GetEnd().x), MM(item.GetEnd().y)))
        for item in fp.GraphicalItems()
        if item.GetLayer() == pcbnew.F_CrtYd
        and item.GetShape() == pcbnew.SHAPE_T_SEGMENT
    ]


def courtyard_loops(fp):
    remaining = courtyard_segments(fp)
    loops = []
    while remaining:
        start, end = remaining.pop(0)
        loop = [start, end]
        while loop[-1] != loop[0]:
            for index, (a, b) in enumerate(remaining):
                if a == loop[-1]:
                    loop.append(b)
                    remaining.pop(index)
                    break
                if b == loop[-1]:
                    loop.append(a)
                    remaining.pop(index)
                    break
            else:
                raise ValueError(f"Open courtyard loop in {fp.GetReference()}")
        loops.append(loop)
    return loops


def loop_bounds(loop):
    xs, ys = zip(*loop)
    return min(xs), min(ys), max(xs), max(ys)


def boxes_intersect(a, b):
    return a[0] < b[2] and a[2] > b[0] and a[1] < b[3] and a[3] > b[1]


def fcu_boxes(fp):
    boxes = [box_mm(pad) for pad in fp.Pads() if pad.IsOnLayer(pcbnew.F_Cu)]
    boxes.extend(box_mm(item) for item in fp.GraphicalItems()
                 if item.GetLayer() == pcbnew.F_Cu)
    return boxes


def colliding_loops(first, second):
    first_loops = courtyard_loops(first)
    second_loops = courtyard_loops(second)
    # Footprints without drawn F.CrtYd loops (common after hand edits) still
    # collide by their footprint bounding box.
    if not first_loops:
        bb = box_mm(first)
        first_loops = [[(bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3])]]
    if not second_loops:
        bb = box_mm(second)
        second_loops = [[(bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3])]]
    selected_first, selected_second = [], []
    for a in first_loops:
        for b in second_loops:
            if boxes_intersect(loop_bounds(a), loop_bounds(b)):
                if a not in selected_first:
                    selected_first.append(a)
                if b not in selected_second:
                    selected_second.append(b)
    return selected_first, selected_second


def bounds_for(loop_groups):
    points = [point for loops in loop_groups for loop in loops for point in loop]
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("board", type=Path)
    parser.add_argument("drc_json", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.board))
    footprints = {fp.GetReference(): fp for fp in board.GetFootprints()}
    report = json.loads(args.drc_json.read_text(encoding="utf-8"))
    pairs = []
    for violation in report.get("violations", []):
        if violation.get("type") != "courtyards_overlap":
            continue
        refs = [item["description"].removeprefix("Footprint ")
                for item in violation.get("items", [])]
        if len(refs) == 2 and all(ref in footprints for ref in refs):
            pairs.append(tuple(refs))

    panel_w, panel_h = 760, 610
    columns = 2
    rows = max(1, math.ceil(len(pairs) / columns))
    image = Image.new("RGB", (columns * panel_w, rows * panel_h), "#0e141b")
    draw = ImageDraw.Draw(image, "RGBA")
    font = ImageFont.load_default(size=24)
    small = ImageFont.load_default(size=18)

    if not pairs:
        draw.rounded_rectangle((80, 120, columns * panel_w - 80, panel_h - 120),
                               radius=24, fill="#15212c", outline="#35d69f", width=4)
        draw.text((columns * panel_w // 2, panel_h // 2 - 28),
                  "NO COURTYARD INTERSECTIONS", fill="#7af0c6", font=font, anchor="mm")
        draw.text((columns * panel_w // 2, panel_h // 2 + 24),
                  "KiCad DRC reported 0 courtyards_overlap violations", fill="#dbe7f2", font=small, anchor="mm")

    for index, pair in enumerate(pairs):
        ox = (index % columns) * panel_w
        oy = (index // columns) * panel_h
        fps = [footprints[ref] for ref in pair]
        loop_groups = colliding_loops(*fps)
        x1, y1, x2, y2 = bounds_for(loop_groups)
        margin = 0.8
        x1, y1, x2, y2 = x1-margin, y1-margin, x2+margin, y2+margin
        scale = min((panel_w-60)/(x2-x1), (panel_h-100)/(y2-y1))

        def point(x, y):
            return ox+30+(x-x1)*scale, oy+70+(y-y1)*scale

        draw.rectangle((ox+10, oy+10, ox+panel_w-10, oy+panel_h-10),
                       fill="#15212c", outline="#516170", width=2)
        draw.text((ox+25, oy+22), f"{pair[0]} / {pair[1]}", fill="white", font=font)
        colors = ((53, 210, 255, 210), (255, 194, 70, 210))
        visible_bounds = (x1, y1, x2, y2)
        for fp, loops, color in zip(fps, loop_groups, colors):
            for bx1, by1, bx2, by2 in fcu_boxes(fp):
                if not boxes_intersect((bx1, by1, bx2, by2), visible_bounds):
                    continue
                draw.rectangle((*point(bx1, by1), *point(bx2, by2)),
                               fill=(*color[:3], 40), outline=color, width=2)
            for loop in loops:
                draw.line([point(*p) for p in loop], fill=(255, 62, 82, 255), width=4)
        draw.text((ox+25, oy+panel_h-42),
                  "F.Cu: cyan/gold   actual F.CrtYd: red",
                  fill="#dbe7f2", font=small)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.output)
    print(f"courtyard_overlap_pairs={len(pairs)} output={args.output}")


if __name__ == "__main__":
    main()
