#!/usr/bin/env python3
"""Arrange an already-isolated Motor 1 cell as a routable three-phase power stage."""

from __future__ import annotations

import argparse
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM
CELL_W = 54.29
CELL_H = 78.61
HIGH_CURRENT = {
    "J1101", "J1102", "D1101",
    "Q1101", "Q1102", "Q1103", "Q1104", "Q1105", "Q1106",
    "R1120", "R1121", "R1122", "R1123",
    "C1105", "C1106", "C1131", "C1132", "C1133", "C1134", "C1135", "C1136",
}


def set_pose(board: pcbnew.BOARD, reference: str, x: float, y: float, angle: float) -> None:
    fp = board.FindFootprintByReference(reference)
    if fp is None:
        raise KeyError(reference)
    fp.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    fp.SetOrientationDegrees(angle)


def set_pad_positions(board: pcbnew.BOARD, reference: str, positions: dict[str, tuple[float, float]]) -> None:
    fp = board.FindFootprintByReference(reference)
    if fp is None:
        raise KeyError(reference)
    pads = {pad.GetNumber(): pad for pad in fp.Pads()}
    for number, (x, y) in positions.items():
        pads[number].SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))


def replace_outline(board: pcbnew.BOARD) -> None:
    for item in list(board.GetDrawings()):
        if item.GetLayer() == pcbnew.Edge_Cuts:
            board.Remove(item)
    corners = ((0.0, 0.0), (CELL_W, 0.0), (CELL_W, CELL_H), (0.0, CELL_H))
    for start, end in zip(corners, corners[1:] + corners[:1]):
        segment = pcbnew.PCB_SHAPE(board)
        segment.SetShape(pcbnew.SHAPE_T_SEGMENT)
        segment.SetLayer(pcbnew.Edge_Cuts)
        segment.SetStart(pcbnew.VECTOR2I(MM(start[0]), MM(start[1])))
        segment.SetEnd(pcbnew.VECTOR2I(MM(end[0]), MM(end[1])))
        segment.SetWidth(MM(0.05))
        board.Add(segment)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.source))
    print(f"loaded footprints={len(board.GetFootprints())}", flush=True)
    for item in list(board.GetTracks()):
        board.Remove(item)
    for zone in list(board.Zones()):
        board.Remove(zone)
    print("cleared copper", flush=True)
    # Preserve the hand-cell outline. KiCad 9's Python wrappers invalidate
    # unrelated board objects after deleting Edge.Cuts in-process.
    references = {fp.GetReference() for fp in board.GetFootprints()}
    missing = sorted(HIGH_CURRENT - references)
    foreign = sorted(ref for ref in references if ref != "TH1" and not ref.startswith(("C11", "D11", "FB11", "J11", "PS11", "Q11", "R11", "U11", "Y11")))
    if missing:
        raise SystemExit(f"source is missing high-current footprints: {', '.join(missing)}")
    if foreign:
        raise SystemExit(f"source is not an isolated Motor 1 cell; foreign references: {', '.join(foreign[:12])}")
    print("validated references", flush=True)

    # Edge-facing lugs and short, aligned three-phase power train.
    set_pose(board, "J1101", 27.15, 6.8, 0.0)
    set_pad_positions(board, "J1101", {"1": (17.0, 6.8), "2": (37.3, 6.8)})
    set_pose(board, "R1123", 27.15, 15.5, 270.0)
    for x, high, low, shunt in (
        (9.0, "Q1101", "Q1102", "R1120"),
        (27.15, "Q1103", "Q1104", "R1121"),
        (45.3, "Q1105", "Q1106", "R1122"),
    ):
        set_pose(board, high, x, 29.0, 90.0)
        set_pose(board, low, x, 45.5, 90.0)
        set_pose(board, shunt, x, 58.0, 270.0)
    set_pose(board, "J1102", 27.15, 71.0, 0.0)
    set_pad_positions(board, "J1102", {"1": (9.0, 71.0), "2": (27.15, 71.0), "3": (45.3, 71.0)})
    print("placed load chain", flush=True)

    # Clamp and local DC-link ceramics remain part of the frozen power stage.
    set_pose(board, "D1101", 44.5, 8.0, 90.0)
    for ref, x, y, angle in (
        ("C1105", 3.0, 16.0, 90.0), ("C1106", 6.2, 16.0, 90.0),
        ("C1131", 10.0, 16.0, 90.0), ("C1132", 14.0, 16.0, 90.0),
        ("C1133", 40.0, 16.0, 90.0), ("C1134", 44.0, 16.0, 90.0),
        ("C1135", 48.0, 16.0, 90.0), ("C1136", 52.0, 16.0, 90.0),
    ):
        set_pose(board, ref, x, y, angle)

    # Move every remaining component outside before collision-aware replacement.
    movable = [fp for fp in board.GetFootprints() if fp.GetReference() not in HIGH_CURRENT]
    for index, fp in enumerate(sorted(movable, key=lambda item: item.GetReference())):
        fp.SetLocked(False)
        fp.SetPosition(pcbnew.VECTOR2I(MM(70.0 + (index % 8) * 18.0), MM(8.0 + (index // 8) * 14.0)))
    for fp in board.GetFootprints():
        if fp.GetReference() in HIGH_CURRENT:
            fp.SetLocked(True)

    print("saving", flush=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"footprints={len(board.GetFootprints())} frozen_high_current={len(HIGH_CURRENT)} output={args.output}")


if __name__ == "__main__":
    main()
