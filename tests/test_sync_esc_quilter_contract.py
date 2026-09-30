"""Quilter board metadata must agree with KiCad's live schematic hierarchy."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import shutil
import subprocess


REPO = Path(__file__).resolve().parents[1]
KICAD_PYTHON = Path(r"C:\Program Files\KiCad\9.0\bin\python.exe")
KICAD_CLI = Path(r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe")
SCRIPT = REPO / "tools/hardware/sync_esc_quilter_contract.py"
SOURCE = REPO / "hardware/esc/rev_b/reports/esc_170x160_3x2_v5_quilter.kicad_pcb"
ESC_DIR = REPO / "hardware/esc/rev_b"
WORK = REPO / ".superpowers/sdd/2026-08-30-esc-quilter-parser"


def run(command: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, cwd=REPO, text=True, capture_output=True)


def geometry_digest(board: Path) -> str:
    code = r'''
import hashlib, json, pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
def point(p): return (p.x, p.y)
footprints = []
for fp in b.GetFootprints():
    pads = sorted((p.GetNumber(), point(p.GetPosition()), point(p.GetSize()), int(p.GetShape()), p.GetLayerSet().FmtHex()) for p in fp.Pads())
    footprints.append((fp.GetReference(), point(fp.GetPosition()), fp.GetOrientation().AsTenthsOfADegree(), int(fp.GetLayer()), pads))
copper = []
for item in b.GetTracks():
    if isinstance(item, pcbnew.PCB_VIA):
        copper.append(("v", point(item.GetPosition()), item.GetWidth(item.GetLayer()), item.GetDrillValue(), int(item.GetViaType()), item.GetLayerSet().FmtHex()))
    else:
        copper.append(("t", point(item.GetStart()), point(item.GetEnd()), item.GetWidth(), int(item.GetLayer())))
zones = []
for z in b.Zones():
    bb = z.GetBoundingBox()
    zones.append((bb.GetX(), bb.GetY(), bb.GetRight(), bb.GetBottom(), int(z.GetLayer()), bool(z.GetIsRuleArea()), bool(z.IsKnockout())))
payload = json.dumps((sorted(footprints), sorted(copper), sorted(zones)), separators=(",", ":"))
print(hashlib.sha256(payload.encode()).hexdigest())
'''
    result = run([str(KICAD_PYTHON), "-c", code, str(board)])
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout.strip().splitlines()[-1]


def test_contract_sync_clears_live_kicad_parity_without_moving_geometry():
    if WORK.exists():
        shutil.rmtree(WORK)
    WORK.mkdir(parents=True)
    for name in [
        "esc_rev_b.kicad_pro", "esc_rev_b.kicad_sch", "controller.kicad_sch",
        "power.kicad_sch", "motor_1.kicad_sch", "motor_2.kicad_sch",
        "motor_3.kicad_sch", "motor_4.kicad_sch", "motor_5.kicad_sch",
        "motor_6.kicad_sch", "revb.kicad_sym", "sym-lib-table",
    ]:
        shutil.copy2(ESC_DIR / name, WORK / name)

    netlist = WORK / "fresh.xml"
    export = run([
        str(KICAD_CLI), "sch", "export", "netlist", "--format", "kicadxml",
        "--output", str(netlist),
        str(WORK / "esc_rev_b.kicad_sch"),
    ])
    assert export.returncode == 0, export.stdout + export.stderr

    output = WORK / "esc_rev_b.kicad_pcb"
    before = geometry_digest(SOURCE)
    sync = run([
        str(KICAD_PYTHON), str(SCRIPT), "--source", str(SOURCE),
        "--netlist", str(netlist), "--output", str(output),
    ])
    assert sync.returncode == 0, sync.stdout + sync.stderr
    assert geometry_digest(output) == before

    report = WORK / "parity.json"
    parity = run([
        str(KICAD_CLI), "pcb", "drc", "--format", "json", "--severity-all",
        "--schematic-parity", "--output", str(report), str(output),
    ])
    assert parity.returncode == 0, parity.stdout + parity.stderr
    data = json.loads(report.read_text(encoding="utf-8"))
    assert data["schematic_parity"] == []
    assert "footprint_ids_updated=681" in sync.stdout
    assert "pad_nets_updated=104" in sync.stdout
