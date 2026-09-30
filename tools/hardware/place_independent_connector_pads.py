#!/usr/bin/env python3
"""Place every pad of one connector independently on an isolated KiCad board."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random

import pcbnew


CLEARANCE_MM = 0.30
CELL_BOUNDS = (0.5, 0.5, 49.5, 74.5)


def mm(value: int) -> float:
    return pcbnew.ToMM(value)


def expanded_bbox(pad: pcbnew.PAD, x: float | None = None, y: float | None = None):
    box = pad.GetBoundingBox()
    width = mm(box.GetWidth()) + 2 * CLEARANCE_MM
    height = mm(box.GetHeight()) + 2 * CLEARANCE_MM
    if x is None or y is None:
        cx = mm(pad.GetPosition().x)
        cy = mm(pad.GetPosition().y)
    else:
        cx, cy = x, y
    return (cx - width / 2, cy - height / 2, cx + width / 2, cy + height / 2)


def overlap_area(a, b) -> float:
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    return max(0.0, width) * max(0.0, height)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--reference", default="J1103")
    parser.add_argument("--seed", type=int, default=1103)
    parser.add_argument("--trials", type=int, default=60000)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    footprint = next(
        (item for item in board.GetFootprints() if item.GetReference() == args.reference),
        None,
    )
    if footprint is None:
        raise SystemExit(f"Missing footprint {args.reference}")
    pads = sorted(footprint.Pads(), key=lambda item: int(item.GetNumber()))
    if len(pads) != 5:
        raise SystemExit(f"Expected five pads on {args.reference}, found {len(pads)}")

    original = {
        pad.GetNumber(): (mm(pad.GetPosition().x), mm(pad.GetPosition().y)) for pad in pads
    }
    fixed_boxes = [
        expanded_bbox(pad)
        for fp in board.GetFootprints()
        if fp.GetReference() != args.reference
        for pad in fp.Pads()
        if pad.IsOnLayer(pcbnew.F_Cu)
    ]
    same_net_targets = {}
    for pad in pads:
        same_net_targets[pad.GetNumber()] = [
            (mm(other.GetPosition().x), mm(other.GetPosition().y))
            for fp in board.GetFootprints()
            if fp.GetReference() != args.reference
            for other in fp.Pads()
            if other.GetNetCode() == pad.GetNetCode() and other.GetNetCode() > 0
        ]

    rng = random.Random(args.seed)
    placed_boxes = []
    results = {}
    xmin, ymin, xmax, ymax = CELL_BOUNDS
    # Unique vertical bands make the five independent offsets unmistakable in render.
    bands = [(1.5, 10.5), (12.0, 21.0), (22.5, 31.5), (33.0, 42.0), (43.5, 52.5)]
    for index, pad in enumerate(pads):
        targets = same_net_targets[pad.GetNumber()]
        pad_box = pad.GetBoundingBox()
        pad_width = mm(pad_box.GetWidth()) + 2 * CLEARANCE_MM
        pad_height = mm(pad_box.GetHeight()) + 2 * CLEARANCE_MM
        best = None
        for _ in range(args.trials):
            x = rng.uniform(xmin + 1.0, xmax - 1.0)
            y = rng.uniform(*bands[index])
            candidate = (
                x - pad_width / 2,
                y - pad_height / 2,
                x + pad_width / 2,
                y + pad_height / 2,
            )
            collision = sum(overlap_area(candidate, obstacle) for obstacle in fixed_boxes)
            collision += sum(overlap_area(candidate, obstacle) for obstacle in placed_boxes)
            if targets:
                wire = min(math.hypot(x - tx, y - ty) for tx, ty in targets)
            else:
                wire = 0.0
            # Collision dominates; wire length and a mild left-edge pull break ties.
            score = collision * 1_000_000.0 + wire + 0.04 * x
            if best is None or score < best[0]:
                best = (score, x, y, collision, wire, candidate)
        assert best is not None
        _, x, y, collision, wire, candidate = best
        if collision > 0:
            raise SystemExit(
                f"No clearance-clean position for pad {pad.GetNumber()}; overlap={collision:.6f} mm^2"
            )
        pad.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        placed_boxes.append(candidate)
        results[pad.GetNumber()] = (x, y, wire)

    origin = footprint.GetPosition()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    reloaded = pcbnew.LoadBoard(str(args.output))
    saved_footprint = next(
        item for item in reloaded.GetFootprints() if item.GetReference() == args.reference
    )
    saved_pads = sorted(saved_footprint.Pads(), key=lambda item: int(item.GetNumber()))
    saved_origin = saved_footprint.GetPosition()
    saved_relative = [
        (
            round(mm(pad.GetPosition().x - saved_origin.x), 4),
            round(mm(pad.GetPosition().y - saved_origin.y), 4),
        )
        for pad in saved_pads
    ]
    if len(set(saved_relative)) != 5:
        raise SystemExit(f"Independent-position verification failed: {saved_relative}")
    if len({relative[1] for relative in saved_relative}) != 5:
        raise SystemExit(f"Five distinct Y offsets were not persisted: {saved_relative}")
    if any(
        math.isclose(mm(pad.GetPosition().x), original[pad.GetNumber()][0], abs_tol=0.0001)
        and math.isclose(mm(pad.GetPosition().y), original[pad.GetNumber()][1], abs_tol=0.0001)
        for pad in saved_pads
    ):
        raise SystemExit("At least one pad retained its original absolute position")
    print(f"saved={args.output}")
    print("reloaded_independent_positions=PASS")
    print(f"footprint_origin=({mm(origin.x):.4f},{mm(origin.y):.4f})")
    for pad in pads:
        number = pad.GetNumber()
        x, y, wire = results[number]
        ox, oy = original[number]
        print(
            f"pad={number} original=({ox:.4f},{oy:.4f}) absolute=({x:.4f},{y:.4f}) "
            f"relative=({x-mm(origin.x):.4f},{y-mm(origin.y):.4f}) wire_score={wire:.4f}"
        )


if __name__ == "__main__":
    main()
