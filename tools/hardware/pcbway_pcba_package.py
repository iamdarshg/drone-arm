#!/usr/bin/env python3
"""Create a guarded PCBWay PCBA draft or fabrication package from KiCad files.

Draft mode always emits a PCBWay-format BOM, placement files, and a preflight
report.  Gerbers, drill files, IPC-D-356, and an upload ZIP are emitted only
when ``--release`` is requested and every release gate passes.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
import shutil
import subprocess
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable
import xml.etree.ElementTree as ET


PLACEHOLDER_MANUFACTURERS = {"", "commodity / unspecified", "generic", "unspecified"}
REFERENCE_COLUMNS = {"ref", "reference", "reference designator", "designator"}
PCBWAY_BOM_COLUMNS = [
    "Line#",
    "Quantity Per",
    "Reference Designator",
    "Part Number",
    "Part Description",
    "Package Type",
    "Manufacturer's Name",
    "Manufacturer's Part Number",
    "Distributor's Part Number",
    "Populate",
]


@dataclass(frozen=True)
class BomItem:
    manufacturer: str
    mpn: str
    value: str
    footprint: str
    quantity: int
    references: tuple[str, ...]

    @property
    def is_dnp(self) -> bool:
        return "dnp" in f"{self.value} {self.mpn}".lower()

    @property
    def is_passive(self) -> bool:
        prefix = self.footprint.split(":", 1)[0].lower()
        return prefix.startswith(("resistor", "capacitor", "inductor"))

    @property
    def package_type(self) -> str:
        fp = self.footprint.lower()
        through_hole_markers = (
            "_tht",
            "pinheader",
            "pinsocket",
            "cp_radial",
            "power_lug",
            "throughhole",
            "micro-fit",
            "rfm_sip",
        )
        return "Thru-hole" if any(marker in fp for marker in through_hole_markers) else "Surface mount"

    @property
    def needs_sourcing_review(self) -> bool:
        manufacturer = self.manufacturer.strip().lower()
        has_manufacturer = manufacturer not in PLACEHOLDER_MANUFACTURERS
        has_mpn = bool(self.mpn.strip()) and self.mpn.strip().lower() != "dnp"
        # PCBWay permits value + package for ordinary resistors/capacitors;
        # other populated parts need a manufacturer and a nonempty MPN. Many
        # real ICs have Value == MPN, which is still a valid exact part number.
        return not (
            (has_manufacturer and has_mpn)
            or (self.is_passive and self.value.strip() and self.footprint.strip())
            or self.is_dnp
        )


def parse_references(text: str) -> tuple[str, ...]:
    refs = tuple(sorted({part.strip() for part in text.split(",") if part.strip()}))
    if not refs:
        raise ValueError("BOM row has no reference designators")
    if len(refs) != len([part for part in text.split(",") if part.strip()]):
        raise ValueError(f"BOM row contains duplicate reference designators: {text}")
    return refs


def load_bom(path: Path, board_name: str) -> tuple[list[BomItem], list[str]]:
    required = {"Board", "Manufacturer", "MPN", "Value", "Footprint", "Quantity", "References"}
    items: list[BomItem] = []
    blockers: list[str] = []
    seen_refs: set[str] = set()
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        missing_columns = required - set(reader.fieldnames or [])
        if missing_columns:
            raise ValueError(f"BOM missing required columns: {', '.join(sorted(missing_columns))}")
        for line, row in enumerate(reader, start=2):
            if row["Board"].strip() != board_name:
                continue
            refs = parse_references(row["References"])
            try:
                quantity = int(row["Quantity"])
            except ValueError as exc:
                raise ValueError(f"BOM line {line}: Quantity must be an integer") from exc
            if quantity != len(refs):
                raise ValueError(
                    f"BOM line {line}: Quantity={quantity} but {len(refs)} references are listed"
                )
            duplicate = seen_refs.intersection(refs)
            if duplicate:
                raise ValueError(f"BOM references occur more than once: {', '.join(sorted(duplicate))}")
            seen_refs.update(refs)
            item = BomItem(
                manufacturer=row["Manufacturer"].strip(),
                mpn=row["MPN"].strip(),
                value=row["Value"].strip(),
                footprint=row["Footprint"].strip(),
                quantity=quantity,
                references=refs,
            )
            items.append(item)
            if item.needs_sourcing_review and not item.is_dnp:
                blockers.append(
                    f"Resolve component sourcing for {', '.join(refs)} ({item.value}, {item.footprint})"
                )
    if not items:
        raise ValueError(f"No BOM rows found for board {board_name!r}")
    return items, blockers


def pcbway_bom_rows(items: Iterable[BomItem]) -> list[dict[str, str | int]]:
    output: list[dict[str, str | int]] = []
    for line, item in enumerate(items, start=1):
        description = " ".join(part for part in (item.value, item.footprint) if part)
        output.append(
            {
                "Line#": line,
                "Quantity Per": item.quantity,
                "Reference Designator": ", ".join(item.references),
                "Part Number": item.mpn if item.mpn.lower() != "dnp" else "",
                "Part Description": description,
                "Package Type": item.package_type,
                "Manufacturer's Name": item.manufacturer
                if item.manufacturer.strip().lower() not in PLACEHOLDER_MANUFACTURERS
                else "",
                "Manufacturer's Part Number": item.mpn
                if item.manufacturer.strip().lower() not in PLACEHOLDER_MANUFACTURERS
                and item.mpn.lower() != "dnp"
                else "",
                "Distributor's Part Number": "",
                "Populate": "No - DNP" if item.is_dnp else "Yes",
            }
        )
    return output


def write_pcbway_bom(path: Path, items: list[BomItem]) -> None:
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=PCBWAY_BOM_COLUMNS)
        writer.writeheader()
        writer.writerows(pcbway_bom_rows(items))


def read_position_references(path: Path) -> set[str]:
    with path.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"Empty position file: {path}")
        names = {name.strip().lower(): name for name in reader.fieldnames}
        ref_column = next((names[key] for key in REFERENCE_COLUMNS if key in names), None)
        if ref_column is None:
            raise ValueError(f"Position file has no reference-designator column: {reader.fieldnames}")
        return {row[ref_column].strip() for row in reader if row.get(ref_column, "").strip()}


def inspect_drc(path: Path, board: Path) -> tuple[int, int]:
    report = json.loads(path.read_text(encoding="utf-8"))
    source = report.get("source")
    if source and Path(source).name.lower() != board.name.lower():
        raise ValueError(f"DRC source {source!r} does not match board {board.name!r}")
    return len(report.get("unconnected_items", [])), len(report.get("violations", []))


def read_netlist_references(path: Path) -> set[str]:
    root = ET.parse(path).getroot()
    return {comp.attrib["ref"] for comp in root.findall("./components/comp") if comp.get("ref")}


def inspect_audit(path: Path | None, label: str) -> tuple[bool, str]:
    if path is None:
        return False, f"Missing {label} evidence"
    data = json.loads(path.read_text(encoding="utf-8"))
    passed = bool(data.get("passed"))
    board_path = data.get("board")
    return passed, "" if passed else f"{label} did not pass ({board_path or path.name})"


def board_size_blocker(path: Path | None, maximum: tuple[float, float]) -> str | None:
    if path is None:
        return "Missing outline/layout audit; board-size ceiling cannot be verified"
    data = json.loads(path.read_text(encoding="utf-8"))
    extents = data.get("outline_extents_mm")
    if not isinstance(extents, list) or len(extents) != 4:
        return "Layout audit has no outline_extents_mm"
    width = abs(float(extents[2]) - float(extents[0]))
    height = abs(float(extents[3]) - float(extents[1]))
    mx, my = maximum
    if width > mx + 1e-6 or height > my + 1e-6:
        return f"Board outline {width:g}x{height:g} mm exceeds the {mx:g}x{my:g} mm limit"
    return None


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(command: list[str]) -> None:
    result = subprocess.run(command, text=True, capture_output=True, check=False)
    if result.returncode:
        raise RuntimeError(
            f"Command failed ({result.returncode}): {' '.join(command)}\n{result.stdout}\n{result.stderr}"
        )


def export_release_files(
    cli: str,
    board: Path,
    output: Path,
    layers: str,
    assembly_notes: Path,
) -> Path:
    gerbers = output / "Gerbers"
    drill = output / "Drill"
    gerbers.mkdir()
    drill.mkdir()
    run([cli, "pcb", "export", "gerbers", "--layers", layers, "-o", str(gerbers), str(board)])
    run(
        [
            cli,
            "pcb",
            "export",
            "drill",
            "--drill-origin",
            "plot",
            "--excellon-separate-th",
            "--generate-map",
            "--map-format",
            "pdf",
            "-o",
            str(drill),
            str(board),
        ]
    )
    run([cli, "pcb", "export", "ipcd356", "-o", str(output / "netlist.ipc"), str(board)])
    shutil.copy2(assembly_notes, output / "ASSEMBLY_NOTES.md")
    return output / "PCBWay_PCBA_Release.zip"


def finalize_release_archive(output: Path, archive: Path) -> None:
    files = [
        path
        for path in sorted(output.rglob("*"))
        if path.is_file() and path not in {archive, output / "SHA256SUMS.txt"}
    ]
    sums = [f"{file_sha256(path)}  {path.relative_to(output).as_posix()}" for path in files]
    sums_path = output / "SHA256SUMS.txt"
    sums_path.write_text("\n".join(sums) + "\n", encoding="utf-8")
    with zipfile.ZipFile(archive, "w", compression=zipfile.ZIP_DEFLATED) as bundle:
        for path in [*files, sums_path]:
            bundle.write(path, path.relative_to(output))


def parse_size(text: str) -> tuple[float, float]:
    match = re.fullmatch(r"\s*(\d+(?:\.\d+)?)\s*[xX,]\s*(\d+(?:\.\d+)?)\s*", text)
    if not match:
        raise argparse.ArgumentTypeError("Use WIDTHxHEIGHT in millimetres, for example 150x150")
    return float(match.group(1)), float(match.group(2))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board-name", required=True, help="Board field value in the grouped BOM")
    parser.add_argument("--board", type=Path, required=True)
    parser.add_argument("--bom", type=Path, required=True)
    parser.add_argument("--drc", type=Path, required=True, help="Fresh KiCad JSON DRC report for this board")
    parser.add_argument("--netlist", type=Path, help="KiCad XML netlist exported from the matching schematic")
    parser.add_argument("--output", type=Path, required=True, help="A new or empty output directory")
    parser.add_argument("--max-size-mm", type=parse_size, required=True)
    parser.add_argument("--intent-audit", type=Path)
    parser.add_argument("--layout-audit", type=Path)
    parser.add_argument("--positions", type=Path, help="Optional KiCad placement CSV used for ref parity")
    parser.add_argument("--release", action="store_true", help="Export fabrication files only if all gates pass")
    parser.add_argument("--kicad-cli", default="kicad-cli")
    parser.add_argument("--layers", help="Explicit Gerber layer list; required with --release")
    parser.add_argument("--stackup", help="Exact quoted stackup; required with --release")
    parser.add_argument("--assembly-notes", type=Path, help="Reviewed assembly notes; required with --release")
    args = parser.parse_args()

    if args.output.exists() and any(args.output.iterdir()):
        parser.error(f"Refusing to overwrite non-empty output directory: {args.output}")
    args.output.mkdir(parents=True, exist_ok=True)

    try:
        items, blockers = load_bom(args.bom, args.board_name)
        write_pcbway_bom(args.output / "PCBWay_BOM_DRAFT.csv", items)
        drc_unconnected, drc_violations = inspect_drc(args.drc, args.board)
        if drc_unconnected:
            blockers.append(f"Fresh DRC has {drc_unconnected} unconnected items")
        if drc_violations:
            blockers.append(f"Fresh DRC has {drc_violations} violations")

        bom_refs = {ref for item in items for ref in item.references}
        if args.netlist:
            netlist_refs = read_netlist_references(args.netlist)
            missing_bom = sorted(netlist_refs - bom_refs)
            extra_bom = sorted(bom_refs - netlist_refs)
            if missing_bom:
                blockers.append(f"Schematic components absent from BOM: {', '.join(missing_bom)}")
            if extra_bom:
                blockers.append(f"BOM references absent from schematic netlist: {', '.join(extra_bom)}")
        if args.positions:
            position_refs = read_position_references(args.positions)
            expected_positions = {
                ref
                for item in items
                if item.package_type == "Surface mount" and not item.is_dnp
                for ref in item.references
            }
            missing_positions = sorted(expected_positions - position_refs)
            extra_positions = sorted(position_refs - expected_positions)
            if missing_positions:
                blockers.append(f"SMT BOM references absent from placement file: {', '.join(missing_positions)}")
            if extra_positions:
                blockers.append(f"Placement references absent from populated SMT BOM: {', '.join(extra_positions)}")

        intent_ok, intent_message = inspect_audit(args.intent_audit, "design-intent audit")
        if not intent_ok:
            blockers.append(intent_message)
        layout_ok, layout_message = inspect_audit(args.layout_audit, "layout audit")
        size_message = board_size_blocker(args.layout_audit, args.max_size_mm)
        if not layout_ok:
            blockers.append(layout_message)
        if size_message:
            blockers.append(size_message)

        release_requirements = {
            "layers": args.layers,
            "stackup": args.stackup,
            "assembly_notes": str(args.assembly_notes) if args.assembly_notes else None,
        }
        if args.release:
            if not args.netlist:
                blockers.append("Release requires a KiCad XML netlist from the matching schematic")
            if not args.layers:
                blockers.append("Release requires an explicit copper/mask/silkscreen/paste/outline layer list")
            if not args.stackup:
                blockers.append("Release requires the exact fabricator-quoted stackup")
            if not args.assembly_notes or not args.assembly_notes.is_file():
                blockers.append("Release requires reviewed PCBWay assembly notes")
            if args.positions is None:
                blockers.append("Release requires a placement CSV for BOM-to-centroid reference parity")

            if not blockers:
                # Position outputs are regenerated from this exact PCB file,
                # with DNP and THT parts intentionally omitted from placement.
                for side, suffix in (("front", "top"), ("back", "bottom")):
                    run(
                        [
                            args.kicad_cli,
                            "pcb",
                            "export",
                            "pos",
                            "--format",
                            "csv",
                            "--units",
                            "mm",
                            "--side",
                            side,
                            "--smd-only",
                            "--exclude-dnp",
                            "--use-drill-file-origin",
                            "-o",
                            str(args.output / f"Centroid_{suffix}.csv"),
                            str(args.board),
                        ]
                    )
                (args.output / "PCBWay_BOM_DRAFT.csv").replace(args.output / "PCBWay_BOM.csv")
                export_release_files(
                    args.kicad_cli, args.board, args.output, args.layers, args.assembly_notes
                )
                shutil.copy2(args.drc, args.output / "FRESH_DRC.json")
                shutil.copy2(args.netlist, args.output / "SCHEMATIC_NETLIST.xml")
                shutil.copy2(args.intent_audit, args.output / "DESIGN_INTENT_AUDIT.json")
                shutil.copy2(args.layout_audit, args.output / "LAYOUT_AUDIT.json")

        release_ready = args.release and not blockers
        report = {
            "status": (
                "READY_FOR_PCBWAY_UPLOAD"
                if release_ready
                else "RELEASE_BLOCKED"
                if args.release
                else "DRAFT_NOT_FOR_PRODUCTION"
            ),
            "board_name": args.board_name,
            "board_file": str(args.board),
            "board_sha256": file_sha256(args.board),
            "max_outline_mm": list(args.max_size_mm),
            "stackup": args.stackup,
            "drc": {"unconnected_items": drc_unconnected, "violations": drc_violations},
            "bom_rows": len(items),
            "bom_references": len(bom_refs),
            "components_needing_sourcing_review": sum(item.needs_sourcing_review for item in items),
            "design_intent_passed": intent_ok,
            "layout_audit_passed": layout_ok and size_message is None,
            "release_requirements": release_requirements,
            "blockers": blockers,
        }
        (args.output / "PCBWAY_PREFLIGHT.json").write_text(
            json.dumps(report, indent=2) + "\n", encoding="utf-8"
        )
        if args.release and not blockers:
            (args.output / "READY_FOR_PCBWAY_UPLOAD.txt").write_text(
                "All automated release gates passed. Upload the contents of this directory to PCBWay.\n",
                encoding="utf-8",
            )
            finalize_release_archive(args.output, args.output / "PCBWay_PCBA_Release.zip")
        print(json.dumps(report, indent=2))
        return 2 if args.release and blockers else 0
    except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exc:
        print(f"PCBWay package preflight failed: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
