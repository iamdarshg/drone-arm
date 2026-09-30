#!/usr/bin/env python3
"""Prepare an isolated 105 x 75 mm compact-main PCB candidate.

The input board is the manually compacted placement reference.  This pass fixes
its four rough Edge.Cuts segments, shifts the CAN interface block right while
preserving its internal placements, and installs six adjacent 1x03 PWM headers
beside J2 with the standard top-to-bottom +5V / PWM / GND pin order.
"""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import pcbnew


DEFAULT_FOOTPRINT_LIBRARY = Path(
    r"C:\Program Files\KiCad\9.0\share\kicad\footprints\Connector_PinHeader_2.54mm.pretty"
)
FOOTPRINT_NAME = "PinHeader_1x03_P2.54mm_Vertical"
EDGE_LEFT = 0.0
EDGE_TOP = 29.5
EDGE_RIGHT = 103.36
EDGE_BOTTOM = 100.0
PWM_X0 = 9.2
PWM_X_PITCH = 3.6
PWM_PAD1_Y = 58.0
CAN_BLOCK_SHIFT_X = 16.5
CAN_BLOCK_REFS = (
    "FL50",
    "U50",
    "U51",
    "C122",
    "C123",
    "R120",
    "R121",
    "R122",
    "Y50",
    "C120",
    "C121",
)


def find_footprint(board: pcbnew.BOARD, reference: str):
    return next(
        (fp for fp in board.GetFootprints() if fp.GetReference() == reference),
        None,
    )


def mm(value: float) -> int:
    return pcbnew.FromMM(value)


def move_footprint(board: pcbnew.BOARD, reference: str, x: float, y: float) -> None:
    footprint = find_footprint(board, reference)
    if footprint is None:
        raise RuntimeError(f"Required footprint {reference} is missing")
    footprint.SetPosition(pcbnew.VECTOR2I_MM(x, y))


def repair_outline(board: pcbnew.BOARD) -> None:
    edges = [drawing for drawing in board.GetDrawings() if drawing.GetLayer() == pcbnew.Edge_Cuts]
    if len(edges) != 4:
        raise RuntimeError(f"Expected 4 rough Edge.Cuts segments, found {len(edges)}")

    # Rebuild the same compact envelope as a closed rectangular outline.  The
    # 103.36 x 70.50 mm result remains within the user's 105 x 75 mm limit.
    corners = (
        ((EDGE_LEFT, EDGE_TOP), (EDGE_RIGHT, EDGE_TOP)),
        ((EDGE_RIGHT, EDGE_TOP), (EDGE_RIGHT, EDGE_BOTTOM)),
        ((EDGE_RIGHT, EDGE_BOTTOM), (EDGE_LEFT, EDGE_BOTTOM)),
        ((EDGE_LEFT, EDGE_BOTTOM), (EDGE_LEFT, EDGE_TOP)),
    )

    def midpoint(drawing) -> tuple[float, float]:
        start, end = drawing.GetStart(), drawing.GetEnd()
        return (
            (pcbnew.ToMM(start.x) + pcbnew.ToMM(end.x)) / 2,
            (pcbnew.ToMM(start.y) + pcbnew.ToMM(end.y)) / 2,
        )

    for drawing in edges:
        x, y = midpoint(drawing)
        if y > 90:
            start, end = corners[2]
        elif x < 5:
            start, end = corners[3]
        elif y < 40:
            start, end = corners[0]
        else:
            start, end = corners[1]
        drawing.SetStart(pcbnew.VECTOR2I_MM(*start))
        drawing.SetEnd(pcbnew.VECTOR2I_MM(*end))


def get_or_create_net(board: pcbnew.BOARD, name: str):
    net = board.FindNet(name)
    if net is None:
        net = pcbnew.NETINFO_ITEM(board, name)
        board.Add(net)
    return net


def add_silk_text(board: pcbnew.BOARD, text: str, x: float, y: float) -> None:
    label = pcbnew.PCB_TEXT(board)
    label.SetText(text)
    label.SetPosition(pcbnew.VECTOR2I_MM(x, y))
    label.SetTextSize(pcbnew.VECTOR2I_MM(0.8, 0.8))
    label.SetTextThickness(mm(0.12))
    label.SetLayer(pcbnew.F_SilkS)
    board.Add(label)


def add_pwm_headers(
    board: pcbnew.BOARD, footprint_library: Path
) -> list[dict[str, float | str]]:
    if not footprint_library.is_dir():
        raise RuntimeError(f"Footprint library was not found: {footprint_library}")
    if PWM_X_PITCH < 2.54:
        raise RuntimeError("PWM header-to-header pitch must be at least 2.54 mm")

    can_5v = get_or_create_net(board, "/CAN_5V")
    can_gnd = get_or_create_net(board, "/CAN_GND")
    u10 = find_footprint(board, "U10")
    if u10 is None:
        raise RuntimeError("Required PWM source MCU U10 is missing")
    u10_pads = {pad.GetNumber(): pad for pad in u10.Pads()}
    headers = []

    for channel in range(1, 7):
        reference = f"J{59 + channel}"
        if find_footprint(board, reference) is not None:
            raise RuntimeError(f"Refusing to duplicate existing {reference}")

        footprint = pcbnew.FootprintLoad(str(footprint_library), FOOTPRINT_NAME)
        if footprint is None:
            raise RuntimeError(f"Could not load {FOOTPRINT_NAME}")

        x = PWM_X0 + (channel - 1) * PWM_X_PITCH
        y = PWM_PAD1_Y
        footprint.SetReference(reference)
        footprint.SetValue(f"ESC_PWM_{channel}")
        footprint.SetPosition(pcbnew.VECTOR2I_MM(x, y))
        footprint.SetOrientationDegrees(0.0)

        ref_field = footprint.Reference()
        ref_field.SetLayer(pcbnew.F_Fab)
        ref_field.SetPosition(pcbnew.VECTOR2I_MM(x, y - 1.45))
        ref_field.SetTextSize(pcbnew.VECTOR2I_MM(0.8, 0.8))
        ref_field.SetTextThickness(mm(0.1))

        pads = {pad.GetNumber(): pad for pad in footprint.Pads()}
        required_pads = {"1", "2", "3"}
        if not required_pads.issubset(pads):
            raise RuntimeError(f"{FOOTPRINT_NAME} does not contain pads 1-3")
        adjacent_pitch = pcbnew.ToMM(
            pads["2"].GetPosition().y - pads["1"].GetPosition().y
        )
        if adjacent_pitch < 2.54 - 1e-6:
            raise RuntimeError(
                f"PWM header pin pitch must be at least 2.54 mm, got {adjacent_pitch:.3f} mm"
            )

        pwm_net = get_or_create_net(board, f"/RP2354B MCU/PWM_ESC{channel}")
        mcu_pad_number = str(42 + channel)
        mcu_pad = u10_pads.get(mcu_pad_number)
        if mcu_pad is None:
            raise RuntimeError(f"U10 PWM output pad {mcu_pad_number} is missing")
        mcu_pad.SetNet(pwm_net)
        # On a vertical 1x03 header, pad 1 is top, pad 2 middle, pad 3 bottom.
        pads["1"].SetNet(can_5v)
        pads["2"].SetNet(pwm_net)
        pads["3"].SetNet(can_gnd)
        board.Add(footprint)
        add_silk_text(board, str(channel), x, 55.0)
        headers.append({"reference": reference, "x_mm": x, "pad1_y_mm": y, "orientation_deg": 0})

    add_silk_text(board, "+5V / PWM / GND", PWM_X0 + 6 * PWM_X_PITCH + 2.0, 70.0)
    return headers


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--footprint-library", type=Path, default=DEFAULT_FOOTPRINT_LIBRARY
    )
    args = parser.parse_args()
    if args.output.exists():
        raise SystemExit(f"Output already exists; refusing to overwrite: {args.output}")
    output_project = args.output.with_suffix(".kicad_pro")
    source_project = args.input.with_suffix(".kicad_pro")
    if output_project.exists():
        raise SystemExit(f"Output project already exists; refusing to overwrite: {output_project}")

    board = pcbnew.LoadBoard(str(args.input))
    repair_outline(board)

    # The USB-C placement stays at the connector edge.  Move the CAN interface
    # as one rigid block to open a compact connector bank next to the ESC input.
    move_footprint(board, "D50", 4.9, 62.65)
    for reference in CAN_BLOCK_REFS:
        footprint = find_footprint(board, reference)
        if footprint is None:
            raise RuntimeError(f"Required CAN-block footprint {reference} is missing")
        p = footprint.GetPosition()
        move_footprint(
            board,
            reference,
            pcbnew.ToMM(p.x) + CAN_BLOCK_SHIFT_X,
            pcbnew.ToMM(p.y),
        )

    headers = add_pwm_headers(board, args.footprint_library)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    if source_project.exists():
        shutil.copy2(source_project, output_project)
    print(
        json.dumps(
            {
                "source": str(args.input),
                "output": str(args.output),
                "project_copy": str(output_project) if source_project.exists() else None,
                "outline_mm": [EDGE_RIGHT - EDGE_LEFT, EDGE_BOTTOM - EDGE_TOP],
                "moved_can_block_mm": CAN_BLOCK_SHIFT_X,
                "moved_ref": "D50",
                "pwm_headers": headers,
                "pin_order": ["+5V", "PWM", "GND"],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
