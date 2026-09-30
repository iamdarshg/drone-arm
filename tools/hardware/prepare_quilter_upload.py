#!/usr/bin/env python3
"""Build and validate a flat Quilter upload set for the Rev-B ESC."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pcbnew


ROOT = Path(__file__).resolve().parents[2]
ESC_DIR = ROOT / "hardware" / "esc" / "rev_b"
DEFAULT_OUTPUT = ESC_DIR / "quilter_upload"
MM = 1_000_000.0


def motor_number(ref: str) -> int | None:
    if match := re.fullmatch(r"TH([1-6])", ref):
        return int(match.group(1))
    match = re.search(r"(\d+)$", ref)
    if not match:
        return None
    number = int(match.group(1))
    for motor in range(1, 7):
        if 1000 + motor * 100 <= number < 1100 + motor * 100:
            return motor
    return None


def schematic_groups(netlist: Path) -> tuple[dict[str, str], set[str]]:
    root = ET.parse(netlist).getroot()
    groups: dict[str, str] = {}
    refs: set[str] = set()
    for component in root.findall("./components/comp"):
        ref = component.attrib["ref"]
        refs.add(ref)
        motor = motor_number(ref)
        if motor is not None:
            groups[ref] = f"motor_{motor}"
            continue
        sheet = component.find("./sheetpath").attrib.get("names", "").lower()
        groups[ref] = "power" if "power" in sheet else "controller"
    return groups, refs


def schematic_contract(netlist: Path):
    root = ET.parse(netlist).getroot()
    library_pins = {
        (part.attrib.get("lib", ""), part.attrib.get("part", "")):
            {pin.attrib["num"] for pin in part.findall("./pins/pin")}
        for part in root.findall("./libparts/libpart")
    }
    paths: dict[str, str] = {}
    pins: dict[str, set[str]] = {}
    footprint_ids: dict[str, str] = {}
    for component in root.findall("./components/comp"):
        ref = component.attrib["ref"]
        if ref.startswith("#"):
            continue
        sheet = component.find("sheetpath")
        sheet_path = sheet.attrib.get("tstamps", "/").rstrip("/") if sheet is not None else ""
        paths[ref] = f"{sheet_path}/{component.findtext('tstamps', '').strip()}"
        source = component.find("libsource")
        key = (source.attrib.get("lib", ""), source.attrib.get("part", ""))
        pins[ref] = library_pins[key]
        footprint_ids[ref] = component.findtext("footprint", "").strip()
    pin_nets: dict[tuple[str, str], str] = {}
    for net in root.findall("./nets/net"):
        name = net.attrib["name"]
        if name.startswith("unconnected-("):
            name = name.replace("/", "{slash}")
        for node in net.findall("node"):
            pin_nets[(node.attrib["ref"], node.attrib["pin"])] = name
    return paths, pins, footprint_ids, pin_nets


def footprint_size(fp: pcbnew.FOOTPRINT) -> tuple[float, float]:
    try:
        box = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        width, height = box.GetWidth() / MM, box.GetHeight() / MM
    except Exception:
        box = fp.GetBoundingBox()
        width, height = box.GetWidth() / MM, box.GetHeight() / MM
    pad_box = fp.GetFpPadsLocalBbox()
    return (
        max(width, pad_box.GetWidth() / MM, 1.0) + 1.0,
        max(height, pad_box.GetHeight() / MM, 1.0) + 1.0,
    )


def move_to_front(fp: pcbnew.FOOTPRINT) -> None:
    if fp.GetLayer() == pcbnew.B_Cu:
        fp.Flip(fp.GetPosition(), False)


def place_group(
    footprints: list[pcbnew.FOOTPRINT],
    x0: float,
    y0: float,
    width_limit: float = 180.0,
) -> tuple[float, float, float, float]:
    x, y, row_height = x0, y0, 0.0
    max_x = x0
    for fp in sorted(footprints, key=lambda item: (-footprint_size(item)[0] * footprint_size(item)[1], item.GetReference())):
        width, height = footprint_size(fp)
        if x + width > x0 + width_limit:
            x = x0
            y += row_height + 2.0
            row_height = 0.0
        move_to_front(fp)
        fp.SetOrientationDegrees(0.0)
        fp.SetPosition(pcbnew.VECTOR2I(int((x + width / 2) * MM), int((y + height / 2) * MM)))
        x += width + 2.0
        row_height = max(row_height, height)
        max_x = max(max_x, x)
    return x0, y0, max_x, y + row_height


def remove_copper(board: pcbnew.BOARD) -> None:
    for item in list(board.GetTracks()):
        board.Remove(item)
    for zone in list(board.Zones()):
        board.Remove(zone)


def build_board(source: Path, destination: Path, netlist: Path) -> dict[str, object]:
    board = pcbnew.LoadBoard(str(source))
    groups, expected_refs = schematic_groups(netlist)
    grouped: dict[str, list[pcbnew.FOOTPRINT]] = {
        "power": [],
        "controller": [],
        **{f"motor_{motor}": [] for motor in range(1, 7)},
    }
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref not in groups:
            raise RuntimeError(f"Footprint {ref} is absent from the schematic netlist")
        grouped[groups[ref]].append(fp)
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)
    actual_refs = {fp.GetReference() for fp in board.GetFootprints()}
    return {
        "expected_refs": expected_refs,
        "actual_refs": actual_refs,
        "group_populations": {name: len(items) for name, items in grouped.items()},
        "source_layout_preserved": sha256(source) == sha256(destination),
    }


def bbox_mm(fp: pcbnew.FOOTPRINT) -> tuple[float, float, float, float]:
    box = fp.GetBoundingBox()
    return box.GetX() / MM, box.GetY() / MM, box.GetRight() / MM, box.GetBottom() / MM


def intersects_board(
    box: tuple[float, float, float, float],
    board_bounds: tuple[float, float, float, float],
) -> bool:
    x0, y0, x1, y1 = box
    bx0, by0, bx1, by1 = board_bounds
    return x0 < bx1 and x1 > bx0 and y0 < by1 and y1 > by0


def edge_extents(board: pcbnew.BOARD) -> tuple[float, float, float, float]:
    points: list[tuple[float, float]] = []
    for item in board.GetDrawings():
        if item.GetLayer() != pcbnew.Edge_Cuts:
            continue
        if hasattr(item, "GetStart") and hasattr(item, "GetEnd"):
            for point in (item.GetStart(), item.GetEnd()):
                points.append((point.x / MM, point.y / MM))
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def validate(
    board_path: Path,
    expected_refs: set[str],
    source_layout_preserved: bool,
    netlist: Path,
    expected_width: float,
    expected_height: float,
    enforce_parser_contract: bool = False,
) -> dict[str, object]:
    board = pcbnew.LoadBoard(str(board_path))
    refs = [fp.GetReference() for fp in board.GetFootprints()]
    expected_paths, expected_pins, expected_footprint_ids, expected_pin_nets = schematic_contract(netlist)
    path_mismatches = sorted(
        fp.GetReference() for fp in board.GetFootprints()
        if fp.GetPath().AsString() != expected_paths.get(fp.GetReference(), "")
    )
    pin_mismatches = sorted(
        fp.GetReference() for fp in board.GetFootprints()
        if {pad.GetNumber() for pad in fp.Pads() if pad.GetNumber()}
        != expected_pins.get(fp.GetReference(), set())
    )
    footprint_id_mismatches = sorted(
        fp.GetReference() for fp in board.GetFootprints()
        if fp.GetFPIDAsString() != expected_footprint_ids.get(fp.GetReference(), "")
    )
    pad_net_mismatches = sorted(
        f"{fp.GetReference()}.{pad.GetNumber()}"
        for fp in board.GetFootprints()
        for pad in fp.Pads()
        if pad.GetNumber()
        and str(pad.GetNetname()) != expected_pin_nets.get((fp.GetReference(), pad.GetNumber()), "")
    )
    board_bounds = (0.0, 0.0, expected_width, expected_height)
    inside = sorted(
        fp.GetReference() for fp in board.GetFootprints()
        if intersects_board(bbox_mm(fp), board_bounds)
    )
    outline = edge_extents(board)
    outline_size = (outline[2] - outline[0], outline[3] - outline[1])
    checks = {
        "outline_exact_expected_size": all(
            abs(a - b) <= 0.001 for a, b in zip(outline, board_bounds)
        ),
        "six_copper_layers": board.GetCopperLayerCount() == 6,
        "footprint_parity": set(refs) == expected_refs and len(refs) == len(set(refs)),
        "schematic_path_parity": not path_mismatches,
        "pin_set_parity": not pin_mismatches,
        "source_layout_preserved": source_layout_preserved,
    }
    if enforce_parser_contract:
        checks["footprint_id_parity"] = not footprint_id_mismatches
        checks["pad_net_parity"] = not pad_net_mismatches
    if expected_width == 165.0 and expected_height == 165.0:
        checks["outline_exact_165mm"] = checks["outline_exact_expected_size"]
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "outline_extents_mm": outline,
        "outline_size_mm": outline_size,
        "copper_layers": board.GetCopperLayerCount(),
        "footprint_count": len(refs),
        "schematic_path_mismatch_count": len(path_mismatches),
        "schematic_path_mismatch_refs": path_mismatches,
        "pin_set_mismatch_count": len(pin_mismatches),
        "pin_set_mismatch_refs": pin_mismatches,
        "footprint_id_mismatch_count": len(footprint_id_mismatches),
        "footprint_id_mismatch_refs": footprint_id_mismatches,
        "pad_net_mismatch_count": len(pad_net_mismatches),
        "pad_net_mismatch_pads": pad_net_mismatches,
        "inside_or_overlapping_refs": inside,
        "track_via_count": len(list(board.GetTracks())),
        "zone_count": len(list(board.Zones())),
        "source_layout_preserved": source_layout_preserved,
    }


def copy_flat_inputs(output: Path, drc_report: Path | None = None) -> list[Path]:
    names = [
        "esc_rev_b.kicad_pro",
        "esc_rev_b.kicad_sch",
        "controller.kicad_sch",
        "power.kicad_sch",
        "motor_1.kicad_sch",
        "motor_2.kicad_sch",
        "motor_3.kicad_sch",
        "motor_4.kicad_sch",
        "motor_5.kicad_sch",
        "motor_6.kicad_sch",
        "revb.kicad_sym",
        "sym-lib-table",
    ]
    copied: list[Path] = []
    for name in names:
        destination = output / name
        shutil.copy2(ESC_DIR / name, destination)
        copied.append(destination)
    for name in (
        "esc_usb_netlist.xml", "esc_usb_erc.json", "esc_usb_audit.json",
    ):
        source = ESC_DIR / "reports" / name
        destination = output / name
        shutil.copy2(source, destination)
        copied.append(destination)
    if drc_report is None:
        drc_report = ESC_DIR / "reports" / "esc_165mm_usb_reconciled_drc.json"
    destination = output / drc_report.name
    shutil.copy2(drc_report, destination)
    copied.append(destination)
    return copied


def copy_parser_inputs(output: Path) -> list[Path]:
    names = [
        "esc_rev_b.kicad_pro",
        "esc_rev_b.kicad_sch",
        "controller.kicad_sch",
        "power.kicad_sch",
        "motor_1.kicad_sch",
        "motor_2.kicad_sch",
        "motor_3.kicad_sch",
        "motor_4.kicad_sch",
        "motor_5.kicad_sch",
        "motor_6.kicad_sch",
    ]
    copied = []
    for name in names:
        destination = output / name
        shutil.copy2(ESC_DIR / name, destination)
        copied.append(destination)
    return copied


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, default=ESC_DIR / "esc_rev_b.kicad_pcb")
    parser.add_argument("--netlist", type=Path, default=ESC_DIR / "reports" / "esc_rev_b_netlist.xml")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--expected-width", type=float, default=165.0)
    parser.add_argument("--expected-height", type=float, default=165.0)
    parser.add_argument("--drc-report", type=Path)
    parser.add_argument("--parser-only", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    nested = [path for path in args.output.iterdir() if path.is_dir()]
    if nested:
        raise RuntimeError(f"flat package output contains directories: {nested}")
    for path in args.output.iterdir():
        path.unlink()
    board_path = args.output / "esc_rev_b.kicad_pcb"
    build = build_board(args.source, board_path, args.netlist)
    if args.parser_only:
        copy_parser_inputs(args.output)
        audit = validate(
            board_path,
            build["expected_refs"],
            build["source_layout_preserved"],
            args.netlist,
            args.expected_width,
            args.expected_height,
            True,
        )
        print(json.dumps(audit, indent=2))
        if not audit["passed"]:
            raise SystemExit(2)
        return
    copied = copy_flat_inputs(args.output, args.drc_report)
    audit = validate(
        board_path,
        build["expected_refs"],
        build["source_layout_preserved"],
        args.netlist,
        args.expected_width,
        args.expected_height,
    )
    audit["group_populations"] = build["group_populations"]
    if args.drc_report is not None:
        drc = json.loads(args.drc_report.read_text(encoding="utf-8"))
        audit["drc_report"] = args.drc_report.name
        audit["drc_violation_count"] = len(drc.get("violations", []))
        audit["drc_unconnected_count"] = len(drc.get("unconnected_items", []))
    audit_path = args.output / "QUILTER_INPUT_AUDIT.json"
    audit_path.write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
    drc_status = ""
    if args.drc_report is not None:
        drc_status = (
            f"Fresh KiCad DRC reports {audit['drc_violation_count']:,} DRC violations "
            f"and {audit['drc_unconnected_count']:,} unconnected items.\n"
            "This is a Quilter routing input and not a fabrication-ready release.\n"
        )
    readme = args.output / "README_UPLOAD.txt"
    readme.write_text(
        "Quilter upload set for the Rev-B six-channel ESC\n\n"
        "Upload the individual .kicad_pcb, .kicad_sch, .kicad_pro, and .kicad_sym files together.\n"
        "Do not ZIP the files; Quilter's current uploader does not accept ZIP or nested directories.\n"
        f"The board is exactly {args.expected_width:g} x {args.expected_height:g} mm, has six copper layers, and contains {audit['footprint_count']} footprints.\n"
        "The user's reconciled hand placement and existing copper are preserved byte-for-byte.\n"
        "Every board footprint carries its matching schematic UUID path and exact symbol pin set.\n"
        f"After parsing, verify Quilter reports {audit['footprint_count']} components, six layers, and a {args.expected_width:g} x {args.expected_height:g} mm outline.\n"
        f"{drc_status}"
        "This high-current ESC still requires explicit placement constraints, busbar design, thermal review, double-pulse testing, and full-load validation.\n",
        encoding="utf-8",
    )
    files = [board_path, *copied, audit_path, readme]
    manifest = args.output / "SHA256SUMS.txt"
    manifest.write_text("".join(f"{sha256(path)}  {path.name}\n" for path in sorted(files)), encoding="utf-8")
    print(json.dumps(audit, indent=2))
    if not audit["passed"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
