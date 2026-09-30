"""PCBWay exports must preserve component identity and fail closed on bad boards."""

from __future__ import annotations

import csv
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest


REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "tools/hardware/pcbway_pcba_package.py"
SPEC = importlib.util.spec_from_file_location("pcbway_pcba_package", SCRIPT)
assert SPEC and SPEC.loader
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def write_bom(path: Path, rows: list[dict[str, str]]) -> None:
    fields = ["Board", "Manufacturer", "MPN", "Value", "Footprint", "Quantity", "References"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def test_passive_value_and_package_are_allowed_for_pcbway_sourcing(tmp_path: Path):
    bom = tmp_path / "bom.csv"
    write_bom(
        bom,
        [
            {
                "Board": "Main",
                "Manufacturer": "Commodity / unspecified",
                "MPN": "10k",
                "Value": "10k 1%",
                "Footprint": "Resistor_SMD:R_0402_1005Metric",
                "Quantity": "2",
                "References": "R1, R2",
            }
        ],
    )
    items, blockers = MODULE.load_bom(bom, "Main")
    assert len(items) == 1
    assert items[0].references == ("R1", "R2")
    assert items[0].package_type == "Surface mount"
    assert not blockers


def test_unspecified_non_passive_part_requires_sourcing_review(tmp_path: Path):
    bom = tmp_path / "bom.csv"
    write_bom(
        bom,
        [
            {
                "Board": "Main",
                "Manufacturer": "Generic",
                "MPN": "GH-4",
                "Value": "ACTUATOR",
                "Footprint": "Connector_JST:JST_GH_1x04",
                "Quantity": "1",
                "References": "J1",
            }
        ],
    )
    _, blockers = MODULE.load_bom(bom, "Main")
    assert blockers == ["Resolve component sourcing for J1 (ACTUATOR, Connector_JST:JST_GH_1x04)"]


def test_known_manufacturer_mpn_equal_to_value_is_still_exact():
    item = MODULE.BomItem(
        manufacturer="Microchip",
        mpn="MCP2518FD-H/QBB",
        value="MCP2518FD-H/QBB",
        footprint="Package_DFN_QFN:DFN-14",
        quantity=1,
        references=("U1",),
    )
    assert not item.needs_sourcing_review


def test_duplicate_bom_references_are_rejected(tmp_path: Path):
    bom = tmp_path / "bom.csv"
    write_bom(
        bom,
        [
            {
                "Board": "Main",
                "Manufacturer": "Yageo",
                "MPN": "RC0402FR-0710KL",
                "Value": "10k",
                "Footprint": "Resistor_SMD:R_0402_1005Metric",
                "Quantity": "1",
                "References": "R1",
            },
            {
                "Board": "Main",
                "Manufacturer": "Yageo",
                "MPN": "RC0402FR-0710KL",
                "Value": "10k",
                "Footprint": "Resistor_SMD:R_0402_1005Metric",
                "Quantity": "1",
                "References": "R1",
            },
        ],
    )
    with pytest.raises(ValueError, match="occur more than once"):
        MODULE.load_bom(bom, "Main")


def test_dnp_is_marked_not_to_populate_in_pcbway_bom():
    item = MODULE.BomItem(
        manufacturer="Commodity / unspecified",
        mpn="120 DNP",
        value="120 DNP",
        footprint="Resistor_SMD:R_0603_1608Metric",
        quantity=1,
        references=("R9",),
    )
    row = MODULE.pcbway_bom_rows([item])[0]
    assert row["Populate"] == "No - DNP"
    assert row["Manufacturer's Part Number"] == ""


def test_known_through_hole_modules_are_not_counted_as_smt_centroids():
    for footprint in (
        "revb:RFM_SIP4_11.5x6_P2.54",
        "Connector_Molex:Molex_Micro-Fit_3.0_43650-0200_1x02_P3.00mm_Horizontal",
    ):
        item = MODULE.BomItem(
            manufacturer="Known",
            mpn="KnownPart",
            value="KnownPart",
            footprint=footprint,
            quantity=1,
            references=("J1",),
        )
        assert item.package_type == "Thru-hole"


def test_drc_report_must_belong_to_selected_board(tmp_path: Path):
    report = tmp_path / "drc.json"
    report.write_text(
        json.dumps({"source": "other.kicad_pcb", "unconnected_items": [], "violations": []}),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="does not match board"):
        MODULE.inspect_drc(report, tmp_path / "selected.kicad_pcb")


def test_layout_size_gate_accepts_limit_and_rejects_larger_candidate(tmp_path: Path):
    audit = tmp_path / "layout.json"
    audit.write_text(
        json.dumps({"outline_extents_mm": [0, 0, 150, 150]}), encoding="utf-8"
    )
    assert MODULE.board_size_blocker(audit, (150, 150)) is None
    assert "exceeds" in MODULE.board_size_blocker(audit, (150, 145))


def test_release_request_with_unconnected_net_creates_blocked_audit_without_fab_exports(
    tmp_path: Path,
):
    board = tmp_path / "board.kicad_pcb"
    board.write_text("board bytes", encoding="utf-8")
    bom = tmp_path / "bom.csv"
    write_bom(
        bom,
        [
            {
                "Board": "Main",
                "Manufacturer": "Commodity / unspecified",
                "MPN": "10k",
                "Value": "10k",
                "Footprint": "Resistor_SMD:R_0402_1005Metric",
                "Quantity": "1",
                "References": "R1",
            }
        ],
    )
    drc = tmp_path / "drc.json"
    drc.write_text(
        json.dumps(
            {
                "source": board.name,
                "unconnected_items": [{"severity": "error"}],
                "violations": [],
            }
        ),
        encoding="utf-8",
    )
    netlist = tmp_path / "netlist.xml"
    netlist.write_text('<export><components><comp ref="R1" /></components></export>', encoding="utf-8")
    intent = tmp_path / "intent.json"
    intent.write_text(json.dumps({"passed": True}), encoding="utf-8")
    layout = tmp_path / "layout.json"
    layout.write_text(
        json.dumps({"passed": True, "outline_extents_mm": [0, 0, 140, 100]}),
        encoding="utf-8",
    )
    positions = tmp_path / "positions.csv"
    positions.write_text("Ref,Val,Package,PosX,PosY,Rot,Side\nR1,10k,R_0402,1,2,0,top\n", encoding="utf-8")
    notes = tmp_path / "assembly.md"
    notes.write_text("Reviewed test notes", encoding="utf-8")
    output = tmp_path / "out"

    result = subprocess.run(
        [
            sys.executable,
            str(SCRIPT),
            "--board-name",
            "Main",
            "--board",
            str(board),
            "--bom",
            str(bom),
            "--drc",
            str(drc),
            "--netlist",
            str(netlist),
            "--output",
            str(output),
            "--max-size-mm",
            "140x100",
            "--intent-audit",
            str(intent),
            "--layout-audit",
            str(layout),
            "--positions",
            str(positions),
            "--assembly-notes",
            str(notes),
            "--layers",
            "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts",
            "--stackup",
            "4-layer FR-4",
            "--release",
        ],
        cwd=REPO,
        text=True,
        capture_output=True,
    )
    assert result.returncode == 2, result.stdout + result.stderr
    report = json.loads((output / "PCBWAY_PREFLIGHT.json").read_text(encoding="utf-8"))
    assert report["status"] == "RELEASE_BLOCKED"
    assert any("unconnected items" in reason for reason in report["blockers"])
    assert not (output / "PCBWay_PCBA_Release.zip").exists()
    assert not (output / "Gerbers").exists()
