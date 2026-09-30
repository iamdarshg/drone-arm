#!/usr/bin/env python3
"""Damped two-stage force placement for the 150 mm one-sided ESC."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random
import re
import sys
import time

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from front_place_esc import MM, Rect, pad_bbox_mm
from prepare_quilter_upload import schematic_groups


BINS = [Rect(0.2, 0.2, 49.6, 74.6), Rect(50.2, 0.2, 49.6, 74.6),
        Rect(100.2, 0.2, 49.6, 74.6), Rect(0.2, 75.2, 49.6, 74.6),
        Rect(50.2, 75.2, 49.6, 74.6), Rect(100.2, 75.2, 49.6, 74.6)]
MIN_CLEARANCE = 0.15
REPULSION_START = 220.0
REPULSION_END = 600.0


def envelope(board: pcbnew.BOARD, fp: pcbnew.FOOTPRINT) -> Rect:
    boxes = [pad.GetBoundingBox() for pad in fp.Pads() if pad.IsOnLayer(pcbnew.F_Cu)]
    boxes.extend(
        item.GetBoundingBox() for item in fp.GraphicalItems()
        if item.GetLayer() == pcbnew.F_Cu
    )
    if not boxes:
        box = pad_bbox_mm(fp)
    else:
        left = min(item.GetX() for item in boxes) / MM
        top = min(item.GetY() for item in boxes) / MM
        right = max(item.GetRight() for item in boxes) / MM
        bottom = max(item.GetBottom() for item in boxes) / MM
        box = Rect(left, top, right - left, bottom - top)
    return Rect(
        box.x - MIN_CLEARANCE, box.y - MIN_CLEARANCE,
        box.w + 2 * MIN_CLEARANCE, box.h + 2 * MIN_CLEARANCE,
    )


def collision_shapes(board: pcbnew.BOARD, fp: pcbnew.FOOTPRINT) -> list[Rect]:
    """Use independent copper pads for power/motor connectors, not their empty span."""
    if fp.GetReference().startswith('J'):
        shapes = []
        for pad in fp.Pads():
            if not pad.IsOnLayer(pcbnew.F_Cu):
                continue
            box = pad.GetBoundingBox()
            shapes.append(Rect(
                box.GetX() / MM - MIN_CLEARANCE,
                box.GetY() / MM - MIN_CLEARANCE,
                box.GetWidth() / MM + 2 * MIN_CLEARANCE,
                box.GetHeight() / MM + 2 * MIN_CLEARANCE,
            ))
        if shapes:
            return shapes
    return [envelope(board, fp)]


def overlap_score(board, dynamic, fixed):
    """Count copper-envelope collisions involving at least one dynamic footprint."""
    dynamic_shapes = [(fp, collision_shapes(board, fp)) for fp in dynamic]
    fixed_shapes = [(fp, collision_shapes(board, fp)) for fp in fixed]
    score = 0
    for index, (_, first_shapes) in enumerate(dynamic_shapes):
        others = dynamic_shapes[index + 1:] + fixed_shapes
        for _, second_shapes in others:
            if any(
                a.x < b.right and a.right > b.x
                and a.y < b.bottom and a.bottom > b.y
                for a in first_shapes for b in second_shapes
            ):
                score += 1
    return score


def settle(board, dynamic, fixed, bounds, edges, ropes, iterations, seed, gravity, timestep,
           randomize=False):
    rng = random.Random(seed)
    refs = [fp.GetReference() for fp in dynamic]
    boxes = {fp.GetReference(): envelope(board, fp) for fp in dynamic + fixed}
    shape_offsets = {}
    for fp in dynamic + fixed:
        ref = fp.GetReference(); anchor = boxes[ref]
        shape_offsets[ref] = [
            Rect(shape.x - anchor.x, shape.y - anchor.y, shape.w, shape.h)
            for shape in collision_shapes(board, fp)
        ]
    pos = {r: [boxes[r].x, boxes[r].y] for r in refs}
    if randomize:
        for r in refs:
            w, h = sizes[r] if 'sizes' in locals() else (boxes[r].w, boxes[r].h)
            pos[r] = [rng.uniform(bounds.x, max(bounds.x, bounds.right - w)),
                      rng.uniform(bounds.y, max(bounds.y, bounds.bottom - h))]
    vel = {r: [rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4)] for r in refs}
    sizes = {r: (boxes[r].w, boxes[r].h) for r in boxes}
    fixed_refs = [fp.GetReference() for fp in fixed]
    edge_list = [(a, b) for a, b in edges if a in pos and (b in pos or b in boxes)]
    rope_list = [(a, b) for a, b in ropes if a in pos and (b in pos or b in boxes)]

    for step in range(iterations):
        repulsion = REPULSION_START + (REPULSION_END - REPULSION_START) * (
            step / max(1, iterations - 1)
        )
        force = {r: [0.0, 0.0] for r in refs}
        all_refs = refs + fixed_refs
        for i, a in enumerate(refs):
            ax, ay = pos[a]; aw, ah = sizes[a]
            acx, acy = ax + aw / 2, ay + ah / 2
            for b in all_refs:
                if a == b:
                    continue
                bx, by = pos[b] if b in pos else (boxes[b].x, boxes[b].y)
                bw, bh = sizes[b]
                best_penetration = None
                for a_shape in shape_offsets[a]:
                    asx, asy = ax + a_shape.x, ay + a_shape.y
                    for b_shape in shape_offsets[b]:
                        bsx, bsy = bx + b_shape.x, by + b_shape.y
                        ox = min(asx + a_shape.w, bsx + b_shape.w) - max(asx, bsx)
                        oy = min(asy + a_shape.h, bsy + b_shape.h) - max(asy, bsy)
                        if ox > 0 and oy > 0:
                            option = (min(ox, oy), ox, oy, a_shape.w * a_shape.h)
                            if best_penetration is None or option[0] > best_penetration[0]:
                                best_penetration = option
                if best_penetration is not None:
                    _, ox, oy, repulsion_area = best_penetration
                    bcx, bcy = bx + bw / 2, by + bh / 2
                    if ox < oy:
                        strength = min(320.0, repulsion / max(0.20, repulsion_area))
                        force[a][0] += (-1 if acx < bcx else 1) * (ox + 0.05) * strength
                    else:
                        strength = min(320.0, repulsion / max(0.20, repulsion_area))
                        force[a][1] += (-1 if acy < bcy else 1) * (oy + 0.05) * strength
        for a, b in edge_list:
            ax, ay = pos[a]; aw, ah = sizes[a]
            bx, by = pos[b] if b in pos else (boxes[b].x, boxes[b].y)
            bw, bh = sizes[b]
            dx = (bx + bw / 2) - (ax + aw / 2); dy = (by + bh / 2) - (ay + ah / 2)
            distance = max(0.001, math.hypot(dx, dy)); excess = max(0.0, distance - 5.0)
            force[a][0] += dx / distance * excess * 0.0015
            force[a][1] += dy / distance * excess * 0.0015
        for a, b in rope_list:
            ax, ay = pos[a]; aw, ah = sizes[a]
            bx, by = pos[b] if b in pos else (boxes[b].x, boxes[b].y)
            bw, bh = sizes[b]
            dx = (bx + bw / 2) - (ax + aw / 2); dy = (by + bh / 2) - (ay + ah / 2)
            distance = max(0.001, math.hypot(dx, dy))
            contact_distance = max((aw + bw) / 2, (ah + bh) / 2) + 0.35
            excess = max(0.0, distance - contact_distance)
            force[a][0] += dx / distance * excess * 0.060
            force[a][1] += dy / distance * excess * 0.060
        temperature = max(0.02, 0.35 * (1 - step / iterations))
        for r in refs:
            w, h = sizes[r]
            center_dx = bounds.x + bounds.w / 2 - (pos[r][0] + w / 2)
            center_dy = bounds.y + bounds.h / 2 - (pos[r][1] + h / 2)
            force[r][0] += center_dx * gravity
            force[r][1] += center_dy * gravity
            if r.startswith('J'):
                cx, cy = pos[r][0] + w / 2, pos[r][1] + h / 2
                distances = {
                    'left': cx - bounds.x, 'right': bounds.right - cx,
                    'top': cy - bounds.y, 'bottom': bounds.bottom - cy,
                }
                nearest = min(distances, key=distances.get)
                if nearest == 'left': force[r][0] -= 0.035
                elif nearest == 'right': force[r][0] += 0.035
                elif nearest == 'top': force[r][1] -= 0.035
                else: force[r][1] += 0.035
            force[r][0] += rng.uniform(-temperature, temperature) * 0.03
            force[r][1] += rng.uniform(-temperature, temperature) * 0.03
            vel[r][0] = (vel[r][0] + force[r][0] * timestep) * 0.72
            vel[r][1] = (vel[r][1] + force[r][1] * timestep) * 0.72
            pos[r][0] = min(max(bounds.x, pos[r][0] + vel[r][0] * timestep), bounds.right - w)
            pos[r][1] = min(max(bounds.y, pos[r][1] + vel[r][1] * timestep), bounds.bottom - h)

    for fp in dynamic:
        ref = fp.GetReference(); old = envelope(board, fp); p = fp.GetPosition()
        fp.SetPosition(pcbnew.VECTOR2I(p.x + round((pos[ref][0] - old.x) * MM),
                                      p.y + round((pos[ref][1] - old.y) * MM)))


def main():
    global MIN_CLEARANCE, REPULSION_START, REPULSION_END
    parser = argparse.ArgumentParser()
    parser.add_argument('board', type=Path)
    parser.add_argument('--netlist', type=Path, required=True)
    parser.add_argument('--stage', choices=['cells', 'extras'], required=True)
    parser.add_argument('--iterations', type=int, default=1400)
    parser.add_argument('--gravity', type=float, default=0.012)
    parser.add_argument('--timestep', type=float, default=0.16)
    parser.add_argument('--restarts', type=int, default=1)
    parser.add_argument('--replicate-canonical-cell', action='store_true')
    parser.add_argument('--seed-offset', type=int, default=0)
    parser.add_argument('--cpu-seconds', type=float, default=0.0)
    parser.add_argument('--repulsion-start', type=float, default=REPULSION_START)
    parser.add_argument('--repulsion-end', type=float, default=REPULSION_END)
    parser.add_argument('--output-board', type=Path)
    parser.add_argument('--isolate-cell', type=int, choices=range(1, 7))
    args = parser.parse_args()
    REPULSION_START = args.repulsion_start
    REPULSION_END = args.repulsion_end
    board = pcbnew.LoadBoard(str(args.board)); groups, _ = schematic_groups(args.netlist)
    MIN_CLEARANCE = board.GetDesignSettings().GetSmallestClearanceValue() / MM
    print(f'minimum_clearance_mm={MIN_CLEARANCE:.3f}')
    fps = list(board.GetFootprints()); by_ref = {fp.GetReference(): fp for fp in fps}
    members = {}
    for fp in fps:
        for pad in fp.Pads():
            if pad.GetNetCode() > 0: members.setdefault(pad.GetNetCode(), set()).add(fp.GetReference())
    edges = set()
    ropes = set()
    for refs in members.values():
        if 1 < len(refs) <= 8:
            ordered = sorted(refs); edges.update((ordered[i], ordered[i + 1]) for i in range(len(ordered) - 1))
    for refs in members.values():
        power_refs = sorted(ref for ref in refs if ref.startswith(('Q', 'J')) or ref.endswith('30'))
        mosfets = [ref for ref in power_refs if ref.startswith('Q')]
        for qref in mosfets:
            ropes.update((qref, other) for other in power_refs if other != qref)
    motors = [[fp for fp in fps if groups[fp.GetReference()] == f'motor_{i + 1}'] for i in range(6)]
    extras = [fp for fp in fps if not groups[fp.GetReference()].startswith('motor_')]
    if args.stage == 'cells':
        if args.isolate_cell:
            isolated_index = args.isolate_cell - 1
            target_cells = [(isolated_index, motors[isolated_index])]
        else:
            target_cells = (
                [(0, motors[0])] if args.replicate_canonical_cell else list(enumerate(motors))
            )
        for index, cell in target_cells:
            initial = {fp.GetReference(): fp.GetPosition() for fp in cell}
            best_score = None
            best_positions = None
            cpu_started = time.process_time()
            restart = 0
            while restart < args.restarts or (
                args.cpu_seconds > 0 and time.process_time() - cpu_started < args.cpu_seconds
            ):
                for fp in cell:
                    fp.SetPosition(initial[fp.GetReference()])
                settle(board, cell, [], BINS[index], edges, ropes, args.iterations,
                       4119 + index * 1009 + args.seed_offset + restart,
                       args.gravity, args.timestep,
                       randomize=True)
                shape_sets = [collision_shapes(board, fp) for fp in cell]
                overlaps = 0
                for first_index, first_shapes in enumerate(shape_sets):
                    for second_shapes in shape_sets[first_index + 1:]:
                        if any(
                            a.x < b.right and a.right > b.x
                            and a.y < b.bottom and a.bottom > b.y
                            for a in first_shapes for b in second_shapes
                        ):
                            overlaps += 1
                score = overlaps
                print(f'cell={index + 1} restart={restart + 1} copper_envelope_overlaps={score}')
                if best_score is None or score < best_score:
                    best_score = score
                    best_positions = {fp.GetReference(): fp.GetPosition() for fp in cell}
                restart += 1
                if args.cpu_seconds > 0:
                    print(f'cpu_seconds={time.process_time() - cpu_started:.1f} best={best_score}')
            for fp in cell:
                fp.SetPosition(best_positions[fp.GetReference()])
            print(f'settled_cell={index + 1} best_copper_envelope_overlaps={best_score}')
        if args.replicate_canonical_cell:
            for target_index in range(1, 6):
                dx = BINS[target_index].x - BINS[0].x
                dy = BINS[target_index].y - BINS[0].y
                source_cell = sorted(motors[0], key=lambda fp: fp.GetReference())
                target_cell = sorted(motors[target_index], key=lambda fp: fp.GetReference())
                if len(source_cell) != len(target_cell):
                    raise RuntimeError('Repeated motor cells have unequal footprint counts')
                for source, target in zip(source_cell, target_cell):
                    source_position = source.GetPosition()
                    target.SetPosition(pcbnew.VECTOR2I(
                        source_position.x + round(dx * MM),
                        source_position.y + round(dy * MM),
                    ))
                    target.SetOrientation(source.GetOrientation())
                print(f'replicated_canonical_cell_to={target_index + 1}')
    else:
        top = [fp for fp in extras if groups[fp.GetReference()] == 'controller']
        bottom = [fp for fp in extras if groups[fp.GetReference()] == 'power']
        motor_fps = [fp for cell in motors for fp in cell]
        edge_box = board.GetBoardEdgesBoundingBox()
        board_x = edge_box.GetX() / MM
        board_y = edge_box.GetY() / MM
        board_w = edge_box.GetWidth() / MM
        board_h = edge_box.GetHeight() / MM
        edge_margin = max(MIN_CLEARANCE, 0.30)
        half_h = board_h / 2
        sections = (
            ('top', top, bottom,
             Rect(board_x + edge_margin, board_y + edge_margin,
                  board_w - 2 * edge_margin, half_h - 2 * edge_margin), 5101),
            ('bottom', bottom, top,
             Rect(board_x + edge_margin, board_y + half_h + edge_margin,
                  board_w - 2 * edge_margin, half_h - 2 * edge_margin), 5102),
        )
        for name, dynamic, other_extras, bounds, base_seed in sections:
            initial = {fp.GetReference(): fp.GetPosition() for fp in dynamic}
            best_score = None
            best_positions = None
            for restart in range(max(1, args.restarts)):
                for fp in dynamic:
                    fp.SetPosition(initial[fp.GetReference()])
                fixed = motor_fps + other_extras
                settle(board, dynamic, fixed, bounds, edges, ropes, args.iterations,
                       base_seed + args.seed_offset + restart, args.gravity,
                       args.timestep, randomize=True)
                score = overlap_score(board, dynamic, fixed)
                print(f'section={name} restart={restart + 1} copper_envelope_overlaps={score}')
                if best_score is None or score < best_score:
                    best_score = score
                    best_positions = {
                        fp.GetReference(): fp.GetPosition() for fp in dynamic
                    }
            for fp in dynamic:
                fp.SetPosition(best_positions[fp.GetReference()])
            print(f'settled_{name}={len(dynamic)} best_copper_envelope_overlaps={best_score}')
    if args.isolate_cell:
        keep_group = f'motor_{args.isolate_cell}'
        for footprint in list(board.GetFootprints()):
            if groups[footprint.GetReference()] != keep_group:
                board.Remove(footprint)
    output_board = args.output_board or args.board
    pcbnew.SaveBoard(str(output_board), board)


if __name__ == '__main__':
    main()
