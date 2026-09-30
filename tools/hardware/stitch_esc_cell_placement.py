#!/usr/bin/env python3
"""Replicate the exact Motor-1 placement, including free pad positions, to all cells."""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM


def target_reference(source: str, motor: int) -> str:
    if source == "TH1":
        return f"TH{motor}"
    match = re.fullmatch(r"([^0-9]*)(\d+)", source)
    if not match:
        raise ValueError(f"Cannot map Motor-1 reference {source}")
    prefix, number_text = match.groups()
    number = int(number_text)
    if not 1100 <= number < 1200:
        raise ValueError(f"Reference is not in Motor-1 range: {source}")
    return f"{prefix}{number + (motor - 1) * 100}"


def canonical_reference(target: str) -> str | None:
    if match := re.fullmatch(r"TH([1-6])", target):
        return "TH1"
    match = re.fullmatch(r"([^0-9]*)(\d+)", target)
    if not match:
        return None
    prefix, number_text = match.groups()
    number = int(number_text)
    for motor in range(1, 7):
        lower = 1000 + motor * 100
        if lower <= number < lower + 100:
            return f"{prefix}{number - (motor - 1) * 100}"
    return None


def translated(point: pcbnew.VECTOR2I, dx: float, dy: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(point.x + MM(dx), point.y + MM(dy))


def fcu_bounds(board: pcbnew.BOARD) -> tuple[float, float, float, float]:
    boxes = []
    for fp in board.GetFootprints():
        boxes.extend(pad.GetBoundingBox() for pad in fp.Pads()
                     if pad.IsOnLayer(pcbnew.F_Cu))
        boxes.extend(item.GetBoundingBox() for item in fp.GraphicalItems()
                     if item.GetLayer() == pcbnew.F_Cu)
    return (
        pcbnew.ToMM(min(box.GetX() for box in boxes)),
        pcbnew.ToMM(min(box.GetY() for box in boxes)),
        pcbnew.ToMM(max(box.GetRight() for box in boxes)),
        pcbnew.ToMM(max(box.GetBottom() for box in boxes)),
    )


def replace_rectangular_outline(board: pcbnew.BOARD, width: float, height: float) -> None:
    for drawing in list(board.GetDrawings()):
        if drawing.GetLayer() == pcbnew.Edge_Cuts:
            board.Remove(drawing)
    corners = ((0.0, 0.0), (width, 0.0), (width, height), (0.0, height))
    for start, end in zip(corners, corners[1:] + corners[:1]):
        line = pcbnew.PCB_SHAPE(board)
        line.SetShape(pcbnew.SHAPE_T_SEGMENT)
        line.SetLayer(pcbnew.Edge_Cuts)
        line.SetWidth(MM(0.05))
        line.SetStart(pcbnew.VECTOR2I_MM(*start))
        line.SetEnd(pcbnew.VECTOR2I_MM(*end))
        board.Add(line)


def mapped_net_name(source: str, motor: int) -> str:
    if motor == 1:
        return source
    return source.replace("Motor 1 power cell", f"Motor {motor} power cell").replace(
        "M1_", f"M{motor}_"
    )


def net_by_name(board: pcbnew.BOARD, name: str) -> pcbnew.NETINFO_ITEM:
    for key, net in board.GetNetsByName().items():
        if str(key) == name:
            return net
    raise KeyError(f"Target board does not contain net {name!r}")


def is_motor_net(name: str) -> bool:
    return bool(re.search(r"(?:^|/)M[1-6]_", name) or re.search(r"Motor [1-6] power cell", name))


def clone_connected_item(
    source: pcbnew.BOARD_CONNECTED_ITEM,
    target: pcbnew.BOARD,
    motor: int,
    dx: float,
    dy: float,
) -> pcbnew.BOARD_CONNECTED_ITEM:
    clone = source.Duplicate()
    clone.Move(pcbnew.VECTOR2I(MM(dx), MM(dy)))
    source_net = str(source.GetNetname())
    if source_net:
        clone.SetNet(net_by_name(target, mapped_net_name(source_net, motor)))
    else:
        clone.SetNetCode(0)
    return clone


def replace_motor_copper(
    target: pcbnew.BOARD,
    source: pcbnew.BOARD,
    offsets: dict[int, tuple[float, float]],
) -> tuple[int, int, int, int]:
    removed_tracks = 0
    removed_zones = 0
    for item in list(target.GetTracks()):
        if is_motor_net(str(item.GetNetname())):
            target.Remove(item)
            removed_tracks += 1
    for zone in list(target.Zones()):
        if is_motor_net(str(zone.GetNetname())):
            target.Remove(zone)
            removed_zones += 1

    source_tracks = list(source.GetTracks())
    source_zones = list(source.Zones())
    for motor, (dx, dy) in offsets.items():
        for item in source_tracks:
            target.Add(clone_connected_item(item, target, motor, dx, dy))
        for zone in source_zones:
            target.Add(clone_connected_item(zone, target, motor, dx, dy))
    return removed_tracks, removed_zones, len(source_tracks) * 6, len(source_zones) * 6


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("full_board", type=Path)
    parser.add_argument("canonical_cell", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cell-gap", type=float, default=5.0)
    parser.add_argument("--board-size", type=float)
    parser.add_argument("--board-width", type=float)
    parser.add_argument("--board-height", type=float)
    parser.add_argument("--copy-copper", action="store_true")
    args = parser.parse_args()

    full = pcbnew.LoadBoard(str(args.full_board))
    cell = pcbnew.LoadBoard(str(args.canonical_cell))
    full_by_ref = {fp.GetReference(): fp for fp in full.GetFootprints()}
    source = {fp.GetReference(): fp for fp in cell.GetFootprints()}
    if len(source) != 93:
        raise RuntimeError(f"Expected 93 canonical cell footprints, found {len(source)}")

    retained_noncanonical = []
    for reference in full_by_ref:
        canonical = canonical_reference(reference)
        if canonical is not None and canonical not in source:
            retained_noncanonical.append(reference)

    board_width = args.board_width or args.board_size or 165.0
    board_height = args.board_height or args.board_size or 165.0

    x0, y0, x1, y1 = fcu_bounds(cell)
    cell_width, cell_height = x1 - x0, y1 - y0
    array_width = 3 * cell_width + 2 * args.cell_gap
    array_height = 2 * cell_height + args.cell_gap
    if array_width > board_width or array_height > board_height:
        raise RuntimeError(
            f"Cell array {array_width:.3f}x{array_height:.3f} mm exceeds "
            f"{board_width:.3f}x{board_height:.3f} mm board"
        )
    left = (board_width - array_width) / 2
    top = (board_height - array_height) / 2
    offsets = {}
    for motor in range(1, 7):
        column = (motor - 1) % 3
        row = (motor - 1) // 3
        offsets[motor] = (
            left - x0 + column * (cell_width + args.cell_gap),
            top - y0 + row * (cell_height + args.cell_gap),
        )

    moved_footprints = 0
    moved_pads = 0
    for motor, (dx, dy) in offsets.items():
        for source_ref, source_fp in source.items():
            target_ref = target_reference(source_ref, motor)
            target_fp = full_by_ref.get(target_ref)
            if target_fp is None:
                raise KeyError(f"Full board is missing {target_ref}")
            target_fp.SetPosition(translated(source_fp.GetPosition(), dx, dy))
            target_fp.SetOrientation(source_fp.GetOrientation())
            source_pads = {str(pad.GetNumber()): pad for pad in source_fp.Pads()}
            target_pads = {str(pad.GetNumber()): pad for pad in target_fp.Pads()}
            if source_pads.keys() != target_pads.keys():
                raise RuntimeError(f"Pad-number mismatch for {source_ref} -> {target_ref}")
            for number, source_pad in source_pads.items():
                target_pad = target_pads[number]
                target_pad.SetPosition(translated(source_pad.GetPosition(), dx, dy))
                target_pad.SetOrientation(source_pad.GetOrientation())
                moved_pads += 1
            moved_footprints += 1

    removed_tracks = removed_zones = added_tracks = added_zones = 0
    if args.copy_copper:
        removed_tracks, removed_zones, added_tracks, added_zones = replace_motor_copper(
            full, cell, offsets
        )
    replace_rectangular_outline(full, board_width, board_height)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), full)
    print(f"canonical_footprints={len(source)}")
    print(f"retained_noncanonical_motor_footprints={len(retained_noncanonical)} refs={','.join(sorted(retained_noncanonical))}")
    print(f"replicated_footprints={moved_footprints} independently_positioned_pads={moved_pads}")
    print(f"cell_fcu_size_mm={cell_width:.6f}x{cell_height:.6f}")
    print(f"cell_gap_mm={args.cell_gap:.3f} array_size_mm={array_width:.6f}x{array_height:.6f}")
    print(f"minimum_cell_gap_mm={args.cell_gap:.6f}")
    print(f"board_size_mm={board_width:.3f}x{board_height:.3f} outer_margins_mm={left:.6f}x{top:.6f}")
    print(
        f"copper_removed_tracks={removed_tracks} copper_removed_zones={removed_zones} "
        f"copper_added_tracks_and_vias={added_tracks} copper_added_zones={added_zones}"
    )
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
