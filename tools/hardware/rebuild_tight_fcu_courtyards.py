#!/usr/bin/env python3
"""Rebuild F.CrtYd as tight polygons 0.20 mm beyond actual F.Cu geometry."""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import pcbnew


MM = pcbnew.ToMM
OFFSET = 0.20
LINE_WIDTH = 0.05
PER_PAD_COURTYARD_RE = re.compile(r"J1[1-6]0[12]")


def bbox_corners(box):
    return [
        (MM(box.GetX()), MM(box.GetY())),
        (MM(box.GetRight()), MM(box.GetY())),
        (MM(box.GetRight()), MM(box.GetBottom())),
        (MM(box.GetX()), MM(box.GetBottom())),
    ]


def cross(origin, a, b):
    return (a[0]-origin[0])*(b[1]-origin[1])-(a[1]-origin[1])*(b[0]-origin[0])


def convex_hull(points):
    points = sorted(set(points))
    if len(points) <= 1:
        return points
    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def line_intersection(p1, direction1, p2, direction2):
    determinant = direction1[0]*direction2[1]-direction1[1]*direction2[0]
    if abs(determinant) < 1e-12:
        return p1
    dx, dy = p2[0]-p1[0], p2[1]-p1[1]
    t = (dx*direction2[1]-dy*direction2[0])/determinant
    return p1[0]+t*direction1[0], p1[1]+t*direction1[1]


def offset_convex_polygon(polygon, distance):
    lines = []
    for index, start in enumerate(polygon):
        end = polygon[(index+1)%len(polygon)]
        dx, dy = end[0]-start[0], end[1]-start[1]
        length = math.hypot(dx, dy)
        nx, ny = dy/length, -dx/length
        lines.append(((start[0]+nx*distance,start[1]+ny*distance),(dx,dy)))
    result = []
    for index, line in enumerate(lines):
        previous = lines[index-1]
        result.append(line_intersection(previous[0],previous[1],line[0],line[1]))
    return result


def geometry_groups(fp):
    if PER_PAD_COURTYARD_RE.fullmatch(fp.GetReference()):
        return [bbox_corners(pad.GetBoundingBox()) for pad in fp.Pads() if pad.IsOnLayer(pcbnew.F_Cu)]
    points = []
    for pad in fp.Pads():
        if pad.IsOnLayer(pcbnew.F_Cu):
            points.extend(bbox_corners(pad.GetBoundingBox()))
    for item in fp.GraphicalItems():
        if item.GetLayer() == pcbnew.F_Cu:
            points.extend(bbox_corners(item.GetBoundingBox()))
    return [points] if points else []


def make_segment(fp, start, end):
    shape = pcbnew.PCB_SHAPE(fp)
    shape.SetShape(pcbnew.SHAPE_T_SEGMENT)
    shape.SetLayer(pcbnew.F_CrtYd)
    shape.SetWidth(pcbnew.FromMM(LINE_WIDTH))
    shape.SetStart(pcbnew.VECTOR2I_MM(*start))
    shape.SetEnd(pcbnew.VECTOR2I_MM(*end))
    return shape


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    before = {fp.GetReference():(fp.GetPosition().x,fp.GetPosition().y,fp.GetOrientationDegrees()) for fp in board.GetFootprints()}
    removals = []
    additions = []
    polygon_count = 0
    for fp in board.GetFootprints():
        for item in fp.GraphicalItems():
            if item.GetLayer() in (pcbnew.F_CrtYd,pcbnew.B_CrtYd):
                removals.append((fp,item))
        for group in geometry_groups(fp):
            hull = convex_hull(group)
            if len(hull) < 3:
                continue
            polygon = offset_convex_polygon(hull,OFFSET)
            polygon_count += 1
            for index,start in enumerate(polygon):
                additions.append((fp,make_segment(fp,start,polygon[(index+1)%len(polygon)])))
    for fp,item in removals:
        fp.Remove(item)
    for fp,item in additions:
        fp.Add(item)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    pcbnew.SaveBoard(str(args.output),board)
    print(f"footprints={len(before)} removed_items={len(removals)} polygons={polygon_count} added_segments={len(additions)}")
    print(f"offset_mm={OFFSET:.3f} source_positions_captured={len(before)}")
    print(f"saved={args.output}")


if __name__=="__main__":
    main()
