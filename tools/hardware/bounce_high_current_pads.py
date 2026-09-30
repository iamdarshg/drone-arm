#!/usr/bin/env python3
"""Damped bouncy-box placement for five independent ESC high-current pads."""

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


def mm(value: int) -> float:
    return pcbnew.ToMM(value)


def size(pad: pcbnew.PAD) -> tuple[float, float]:
    box = pad.GetBoundingBox()
    return mm(box.GetWidth()) + 2 * CLEARANCE, mm(box.GetHeight()) + 2 * CLEARANCE


def box_at(x: float, y: float, width: float, height: float):
    return x - width / 2, y - height / 2, x + width / 2, y + height / 2


def penetration(a, b):
    ox = min(a[2], b[2]) - max(a[0], b[0])
    oy = min(a[3], b[3]) - max(a[1], b[1])
    return ox, oy


def evaluate(pos, pads, sizes, fixed, targets):
    boxes = [box_at(*pos[i], *sizes[i]) for i in range(len(pads))]
    count = 0
    area = 0.0
    for i, box in enumerate(boxes):
        for obstacle in fixed:
            ox, oy = penetration(box, obstacle)
            if ox > 0 and oy > 0:
                count += 1
                area += ox * oy
        for other in boxes[i + 1:]:
            ox, oy = penetration(box, other)
            if ox > 0 and oy > 0:
                count += 1
                area += ox * oy
    wire = 0.0
    for i, target_list in enumerate(targets):
        wire += min((math.dist(pos[i], target) for target in target_list), default=0.0)
    return count, area, wire


def settle(rng, pads, sizes, fixed, targets, iterations, timestep, repulsion_start,
           repulsion_end, rope, initial, jitter):
    xmin, ymin, xmax, ymax = BOUNDS
    pos = []
    for index, (w, h) in enumerate(sizes):
        x = initial[index][0] + rng.uniform(-jitter, jitter)
        y = initial[index][1] + rng.uniform(-jitter, jitter)
        pos.append([
            min(xmax - w / 2, max(xmin + w / 2, x)),
            min(ymax - h / 2, max(ymin + h / 2, y)),
        ])
    vel = [[rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5)] for _ in pads]
    for step in range(iterations):
        progress = step / max(1, iterations - 1)
        repulsion = repulsion_start + (repulsion_end - repulsion_start) * progress
        force = [[0.0, 0.0] for _ in pads]
        boxes = [box_at(*pos[i], *sizes[i]) for i in range(len(pads))]
        for i, box in enumerate(boxes):
            cx, cy = pos[i]
            area_scale = max(1.0, sizes[i][0] * sizes[i][1])
            obstacles = fixed + boxes[:i] + boxes[i + 1:]
            for obstacle in obstacles:
                ox, oy = penetration(box, obstacle)
                if ox <= 0 or oy <= 0:
                    continue
                ocx = (obstacle[0] + obstacle[2]) / 2
                ocy = (obstacle[1] + obstacle[3]) / 2
                strength = repulsion / area_scale
                if ox < oy:
                    force[i][0] += (-1 if cx < ocx else 1) * strength * (ox + 0.05) ** 2
                else:
                    force[i][1] += (-1 if cy < ocy else 1) * strength * (oy + 0.05) ** 2
            # Rope only to this pad's own electrical net destination.
            if targets[i]:
                tx, ty = min(targets[i], key=lambda target: math.dist(pos[i], target))
                dx, dy = tx - cx, ty - cy
                distance = max(0.001, math.hypot(dx, dy))
                pull = min(rope * distance, 220.0)
                force[i][0] += pull * dx / distance
                force[i][1] += pull * dy / distance
            # Hard-wall spring and a little annealed noise prevent edge sticking.
            w, h = sizes[i]
            left, right = xmin + w / 2, xmax - w / 2
            top, bottom = ymin + h / 2, ymax - h / 2
            if cx < left: force[i][0] += repulsion * (left - cx)
            if cx > right: force[i][0] -= repulsion * (cx - right)
            if cy < top: force[i][1] += repulsion * (top - cy)
            if cy > bottom: force[i][1] -= repulsion * (cy - bottom)
            noise = 12.0 * (1.0 - progress)
            force[i][0] += rng.uniform(-noise, noise)
            force[i][1] += rng.uniform(-noise, noise)
        damping = 0.965
        for i in range(len(pads)):
            vel[i][0] = (vel[i][0] + force[i][0] * timestep) * damping
            vel[i][1] = (vel[i][1] + force[i][1] * timestep) * damping
            speed = math.hypot(*vel[i])
            if speed > 5.0:
                vel[i][0] *= 5.0 / speed
                vel[i][1] *= 5.0 / speed
            pos[i][0] += vel[i][0] * timestep
            pos[i][1] += vel[i][1] * timestep
            w, h = sizes[i]
            pos[i][0] = min(xmax - w / 2, max(xmin + w / 2, pos[i][0]))
            pos[i][1] = min(ymax - h / 2, max(ymin + h / 2, pos[i][1]))
    return pos


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--starts", type=int, default=48)
    parser.add_argument("--iterations", type=int, default=18000)
    parser.add_argument("--timestep", type=float, default=0.006)
    parser.add_argument("--repulsion-start", type=float, default=900.0)
    parser.add_argument("--repulsion-end", type=float, default=6500.0)
    parser.add_argument("--rope", type=float, default=7.5)
    parser.add_argument("--jitter", type=float, default=7.0)
    parser.add_argument("--seed", type=int, default=20260829)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.input))
    footprints = {fp.GetReference(): fp for fp in board.GetFootprints()}
    pads = [(ref, pad) for ref in FREE_REFS for pad in sorted(
        footprints[ref].Pads(), key=lambda item: int(item.GetNumber()))]
    sizes = [size(pad) for _, pad in pads]
    initial = [(mm(pad.GetPosition().x), mm(pad.GetPosition().y)) for _, pad in pads]
    fixed = []
    for fp in board.GetFootprints():
        if fp.GetReference() in FREE_REFS:
            continue
        for pad in fp.Pads():
            if pad.IsOnLayer(pcbnew.F_Cu):
                x, y = mm(pad.GetPosition().x), mm(pad.GetPosition().y)
                fixed.append(box_at(x, y, *size(pad)))
    targets = []
    for ref, pad in pads:
        targets.append([
            (mm(other.GetPosition().x), mm(other.GetPosition().y))
            for fp in board.GetFootprints() if fp.GetReference() not in FREE_REFS
            for other in fp.Pads()
            if other.GetNetCode() == pad.GetNetCode() and other.GetNetCode() > 0
        ])

    best = None
    for start in range(args.starts):
        rng = random.Random(args.seed + start * 1009)
        jitter = 0.0 if start == 0 else args.jitter
        pos = settle(rng, pads, sizes, fixed, targets, args.iterations, args.timestep,
                     args.repulsion_start, args.repulsion_end, args.rope, initial, jitter)
        score = evaluate(pos, pads, sizes, fixed, targets)
        key = (score[0], score[1], score[2])
        if best is None or key < best[0]:
            best = key, pos
            print(f"best start={start} collisions={score[0]} overlap_mm2={score[1]:.4f} wire={score[2]:.3f}", flush=True)
    assert best is not None
    _, positions = best
    for (_, pad), (x, y) in zip(pads, positions):
        pad.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))

    phase = [positions[index] for index, (ref, _) in enumerate(pads) if ref == "J1102"]
    area2 = abs((phase[1][0] - phase[0][0]) * (phase[2][1] - phase[0][1])
                - (phase[1][1] - phase[0][1]) * (phase[2][0] - phase[0][0]))
    distances = [round(math.dist(a, b), 3) for a, b in itertools.combinations(positions, 2)]
    if area2 < 1.0 or len(distances) != len(set(distances)):
        raise SystemExit(f"Freedom check failed: phase_area2={area2}, distances={distances}")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output}")
    print(f"phase_noncollinear_doubled_area={area2:.4f}")
    print(f"pairwise_distances={sorted(distances)}")
    for (ref, pad), (x, y) in zip(pads, positions):
        print(f"{ref}.{pad.GetNumber()} {pad.GetNetname()}=({x:.4f},{y:.4f})")


if __name__ == "__main__":
    main()
