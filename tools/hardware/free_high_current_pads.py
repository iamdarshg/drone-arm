#!/usr/bin/env python3
"""Freely place the two power-input and three motor-phase pads in one ESC cell."""

from __future__ import annotations

import argparse
import itertools
import math
from pathlib import Path
import random

import pcbnew


CLEARANCE = 0.30
BOUNDS = (1.0, 1.0, 49.0, 74.0)
FREE_REFS = ("J1101", "J1102")


def to_mm(value: int) -> float:
    return pcbnew.ToMM(value)


def pad_size(pad: pcbnew.PAD) -> tuple[float, float]:
    box = pad.GetBoundingBox()
    return to_mm(box.GetWidth()) + 2 * CLEARANCE, to_mm(box.GetHeight()) + 2 * CLEARANCE


def pad_box(pad: pcbnew.PAD, x: float, y: float):
    width, height = pad_size(pad)
    return x - width / 2, y - height / 2, x + width / 2, y + height / 2


def current_box(pad: pcbnew.PAD):
    position = pad.GetPosition()
    return pad_box(pad, to_mm(position.x), to_mm(position.y))


def overlap(a, b) -> float:
    width = min(a[2], b[2]) - max(a[0], b[0])
    height = min(a[3], b[3]) - max(a[1], b[1])
    return max(0.0, width) * max(0.0, height)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=20260829)
    parser.add_argument("--trials", type=int, default=30000)
    parser.add_argument("--repulsion", type=float, default=10_000_000.0)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    footprints = {fp.GetReference(): fp for fp in board.GetFootprints()}
    if any(ref not in footprints for ref in FREE_REFS):
        raise SystemExit("Missing J1101 or J1102")
    free_pads = [
        (ref, pad)
        for ref in FREE_REFS
        for pad in sorted(footprints[ref].Pads(), key=lambda item: int(item.GetNumber()))
    ]
    if len(free_pads) != 5:
        raise SystemExit(f"Expected five high-current pads, found {len(free_pads)}")

    originals = {
        (ref, pad.GetNumber()): (to_mm(pad.GetPosition().x), to_mm(pad.GetPosition().y))
        for ref, pad in free_pads
    }
    fixed_boxes = [
        current_box(pad)
        for fp in board.GetFootprints()
        if fp.GetReference() not in FREE_REFS
        for pad in fp.Pads()
        if pad.IsOnLayer(pcbnew.F_Cu)
    ]
    targets = {}
    for ref, pad in free_pads:
        targets[(ref, pad.GetNumber())] = [
            (to_mm(other.GetPosition().x), to_mm(other.GetPosition().y))
            for fp in board.GetFootprints()
            if fp.GetReference() not in FREE_REFS
            for other in fp.Pads()
            if other.GetNetCode() == pad.GetNetCode() and other.GetNetCode() > 0
        ]

    rng = random.Random(args.seed)
    placed_boxes = []
    placed_points = []
    result = {}
    xmin, ymin, xmax, ymax = BOUNDS
    # Largest pads first makes clearance-clean packing substantially easier.
    free_pads.sort(key=lambda item: pad_size(item[1])[0] * pad_size(item[1])[1], reverse=True)
    for ref, pad in free_pads:
        width, height = pad_size(pad)
        best = None
        for _ in range(args.trials):
            x = rng.uniform(xmin + width / 2, xmax - width / 2)
            y = rng.uniform(ymin + height / 2, ymax - height / 2)
            candidate = pad_box(pad, x, y)
            collision = sum(overlap(candidate, box) for box in fixed_boxes)
            collision += sum(overlap(candidate, box) for box in placed_boxes)
            net_targets = targets[(ref, pad.GetNumber())]
            wire = min((math.hypot(x - tx, y - ty) for tx, ty in net_targets), default=0.0)
            # No inter-pad spring, pitch, line, band, or target-spacing term exists here.
            score = collision * args.repulsion + wire + rng.random() * 0.02
            if best is None or score < best[0]:
                best = score, x, y, collision, candidate
        assert best is not None
        _, x, y, collision, candidate = best
        pad.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        placed_boxes.append(candidate)
        placed_points.append((x, y))
        result[(ref, pad.GetNumber())] = (x, y)
        print(f"placement_overlap_area {ref}.{pad.GetNumber()}={collision:.6f} mm^2")

    # Explicitly reject the two failure modes the user identified.
    phase_points = [result[("J1102", str(number))] for number in (1, 2, 3)]
    area2 = abs(
        (phase_points[1][0] - phase_points[0][0]) * (phase_points[2][1] - phase_points[0][1])
        - (phase_points[1][1] - phase_points[0][1]) * (phase_points[2][0] - phase_points[0][0])
    )
    if area2 < 1.0:
        raise SystemExit(f"A/B/C are still effectively collinear: doubled_area={area2:.4f}")
    distances = sorted(
        round(math.dist(a, b), 3) for a, b in itertools.combinations(placed_points, 2)
    )
    if len(set(distances)) != len(distances):
        raise SystemExit(f"At least two high-current inter-pad distances are still equal: {distances}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    reloaded = pcbnew.LoadBoard(str(args.output))
    persisted = {fp.GetReference(): fp for fp in reloaded.GetFootprints()}
    print(f"saved={args.output}")
    print(f"phase_noncollinear_doubled_area={area2:.4f} PASS")
    print(f"all_pairwise_distances_unique=PASS distances={distances}")
    for ref in FREE_REFS:
        origin = persisted[ref].GetPosition()
        for pad in sorted(persisted[ref].Pads(), key=lambda item: int(item.GetNumber())):
            x, y = to_mm(pad.GetPosition().x), to_mm(pad.GetPosition().y)
            old_x, old_y = originals[(ref, pad.GetNumber())]
            print(
                f"{ref}.{pad.GetNumber()} net={pad.GetNetname()} original=({old_x:.4f},{old_y:.4f}) "
                f"absolute=({x:.4f},{y:.4f}) relative=({x-to_mm(origin.x):.4f},{y-to_mm(origin.y):.4f})"
            )


if __name__ == "__main__":
    main()
