"""Regression checks for the routed six-cell ESC and its Quilter package."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess


REPO = Path(__file__).resolve().parents[1]
KICAD_PYTHON = Path(r"C:\Program Files\KiCad\9.0\bin\python.exe")
STITCH = REPO / "tools/hardware/stitch_esc_cell_placement.py"
PACKAGE = REPO / "tools/hardware/prepare_quilter_upload.py"
FULL = REPO / "hardware/esc/rev_b/reports/esc_165mm_usb_reconciled.kicad_pcb"
CELL = REPO / "hardware/esc/rev_b/reports/esc_cell1_60a_rearchitected_v5.kicad_pcb"
NETLIST = REPO / "hardware/esc/rev_b/reports/esc_usb_netlist.xml"
DRC = REPO / "hardware/esc/rev_b/reports/esc_170x160_3x2_v5_quilter_drc.json"
WORK = REPO / ".superpowers/sdd/2026-08-30-esc-3x2-quilter"
BOARD = WORK / "esc_170x160_3x2_v5.kicad_pcb"
PARSER_FIXED = REPO / "hardware/esc/rev_b/reports/esc_170x160_3x2_v5_quilter_parser_fixed.kicad_pcb"
UPLOAD = WORK / "quilter-upload"
PARSER_UPLOAD = WORK / "quilter-parser-upload"


def run(command: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, cwd=REPO, text=True, capture_output=True)


def inspect_board(path: Path) -> dict[str, object]:
    code = r'''
import json, pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
tracks = list(b.GetTracks())
zones = list(b.Zones())
points = []
for item in b.GetDrawings():
    if item.GetLayer() == pcbnew.Edge_Cuts:
        points.extend((item.GetStart(), item.GetEnd()))
print(json.dumps({
    "footprints": len(list(b.GetFootprints())),
    "tracks_and_vias": len(tracks),
    "zones": len(zones),
    "outline": [
        min(p.x for p in points) / 1e6,
        min(p.y for p in points) / 1e6,
        max(p.x for p in points) / 1e6,
        max(p.y for p in points) / 1e6,
    ],
    "extra_refs": sorted(
        fp.GetReference() for fp in b.GetFootprints()
        if fp.GetReference() in {
            "R1180", "R1181", "U1107", "R1280", "R1281", "U1207",
            "R1380", "R1381", "U1307", "R1480", "R1481", "U1407",
            "R1580", "R1581", "U1507", "R1680", "R1681", "U1607",
        }
    ),
}))
'''
    result = run([str(KICAD_PYTHON), "-c", code, str(path)])
    assert result.returncode == 0, result.stdout + result.stderr
    return json.loads(result.stdout[result.stdout.index("{"):])


def test_stitcher_clones_routed_cell_and_retains_all_schematic_extras():
    WORK.mkdir(parents=True, exist_ok=True)
    result = run([
        str(KICAD_PYTHON), str(STITCH), str(FULL), str(CELL), str(BOARD),
        "--cell-gap", "2.5", "--board-width", "170", "--board-height", "160",
        "--copy-copper",
    ])
    assert result.returncode == 0, result.stdout + result.stderr
    audit = inspect_board(BOARD)
    assert audit["outline"] == [0.0, 0.0, 170.0, 160.0]
    assert audit["footprints"] == 681
    assert audit["tracks_and_vias"] == 2676
    assert audit["zones"] == 114
    assert len(audit["extra_refs"]) == 18
    assert "minimum_cell_gap_mm=2.500000" in result.stdout


def test_quilter_package_accepts_rectangular_board_and_preserves_it():
    result = run([
        str(KICAD_PYTHON), str(PACKAGE),
        "--source", str(BOARD), "--netlist", str(NETLIST),
        "--output", str(UPLOAD),
        "--expected-width", "170", "--expected-height", "160",
        "--drc-report", str(DRC),
    ])
    assert result.returncode == 0, result.stdout + result.stderr
    audit = json.loads((UPLOAD / "QUILTER_INPUT_AUDIT.json").read_text(encoding="utf-8"))
    assert audit["checks"]["outline_exact_expected_size"] is True
    assert audit["outline_size_mm"] == [170.0, 160.0]
    assert audit["checks"]["footprint_parity"] is True
    assert audit["checks"]["schematic_path_parity"] is True
    assert audit["checks"]["pin_set_parity"] is True
    assert audit["checks"]["source_layout_preserved"] is True
    assert audit["drc_report"] == DRC.name
    assert audit["drc_violation_count"] == 1342
    assert audit["drc_unconnected_count"] == 499
    assert (UPLOAD / DRC.name).is_file()
    assert not (UPLOAD / "esc_165mm_usb_reconciled_drc.json").exists()
    readme = (UPLOAD / "README_UPLOAD.txt").read_text(encoding="utf-8")
    assert "1,342 DRC violations and 499 unconnected items" in readme
    assert "not a fabrication-ready release" in readme
    assert not [path for path in UPLOAD.iterdir() if path.is_dir()]


def test_parser_only_package_contains_only_native_project_inputs():
    result = run([
        str(KICAD_PYTHON), str(PACKAGE),
        "--source", str(PARSER_FIXED), "--netlist", str(NETLIST),
        "--output", str(PARSER_UPLOAD),
        "--expected-width", "170", "--expected-height", "160",
        "--parser-only",
    ])
    assert result.returncode == 0, result.stdout + result.stderr
    assert {path.name for path in PARSER_UPLOAD.iterdir()} == {
        "esc_rev_b.kicad_pcb", "esc_rev_b.kicad_pro", "esc_rev_b.kicad_sch",
        "controller.kicad_sch", "power.kicad_sch", "motor_1.kicad_sch",
        "motor_2.kicad_sch", "motor_3.kicad_sch", "motor_4.kicad_sch",
        "motor_5.kicad_sch", "motor_6.kicad_sch",
    }
    hierarchy = run([
        str(Path(r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe")),
        "sch", "export", "netlist", "--format", "kicadxml",
        "--output", str(WORK / "parser-only-netlist.xml"),
        str(PARSER_UPLOAD / "esc_rev_b.kicad_sch"),
    ])
    assert hierarchy.returncode == 0, hierarchy.stdout + hierarchy.stderr


def test_parser_only_package_rejects_stale_footprint_and_pad_contract():
    result = run([
        str(KICAD_PYTHON), str(PACKAGE),
        "--source", str(BOARD), "--netlist", str(NETLIST),
        "--output", str(WORK / "rejected-parser-upload"),
        "--expected-width", "170", "--expected-height", "160",
        "--parser-only",
    ])
    assert result.returncode == 2, result.stdout + result.stderr
    assert '"footprint_id_parity": false' in result.stdout
    assert '"pad_net_parity": false' in result.stdout
