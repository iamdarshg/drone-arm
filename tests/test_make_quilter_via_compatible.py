"""Quilter compatibility copy must not contain unsupported blind/buried vias."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess


REPO = Path(__file__).resolve().parents[1]
KICAD_PYTHON = Path(r"C:\Program Files\KiCad\9.0\bin\python.exe")
SCRIPT = REPO / "tools/hardware/make_quilter_via_compatible.py"
SOURCE = REPO / "hardware/esc/rev_b/reports/esc_170x160_3x2_v5_quilter_parser_fixed.kicad_pcb"
OUTPUT = REPO / ".superpowers/sdd/2026-08-30-quilter-via-compat/converted.kicad_pcb"


def test_converts_only_blind_via_spans_to_through_hole():
    inspect = r'''
import json, pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
vias = [t for t in b.GetTracks() if isinstance(t, pcbnew.PCB_VIA)]
print(json.dumps({
    "footprints": len(list(b.GetFootprints())),
    "tracks": len(list(b.GetTracks())),
    "zones": len(list(b.Zones())),
    "blind": sum(v.GetViaType() == pcbnew.VIATYPE_BLIND_BURIED for v in vias),
    "through": sum(v.GetViaType() == pcbnew.VIATYPE_THROUGH for v in vias),
    "bad_spans": sum(
        v.TopLayer() != pcbnew.F_Cu or v.BottomLayer() != pcbnew.B_Cu
        for v in vias
    ),
}))
'''
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    result = subprocess.run(
        [str(KICAD_PYTHON), str(SCRIPT), str(SOURCE), str(OUTPUT)],
        cwd=REPO,
        text=True,
        capture_output=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "converted_blind_vias=1068" in result.stdout

    result = subprocess.run(
        [str(KICAD_PYTHON), "-c", inspect, str(OUTPUT)],
        cwd=REPO,
        text=True,
        capture_output=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    audit = json.loads(result.stdout[result.stdout.index("{"):])
    assert audit == {
        "footprints": 681,
        "tracks": 2676,
        "zones": 114,
        "blind": 0,
        "through": 2064,
        "bad_spans": 0,
    }


def test_external_named_pours_mode_removes_unsupported_internal_and_no_net_zones():
    output = OUTPUT.with_name("external-named-pours.kicad_pcb")
    inspect = r'''
import json, pcbnew, sys
b = pcbnew.LoadBoard(sys.argv[1])
zones = list(b.Zones())
print(json.dumps({
    "zones": len(zones),
    "unnamed": sum(not z.GetZoneName() for z in zones),
    "no_net": sum(z.GetNetCode() <= 0 for z in zones),
    "non_external": sum(
        any(layer not in (pcbnew.F_Cu, pcbnew.B_Cu)
            for layer in range(pcbnew.PCB_LAYER_ID_COUNT)
            if z.GetLayerSet().Contains(layer))
        for z in zones
    ),
    "names_unique": len({z.GetZoneName() for z in zones}) == len(zones),
}))
'''
    result = subprocess.run(
        [
            str(KICAD_PYTHON), str(SCRIPT), str(SOURCE), str(output),
            "--external-named-pours-only",
        ],
        cwd=REPO,
        text=True,
        capture_output=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert "removed_unsupported_zones=60" in result.stdout
    assert "named_external_zones=54" in result.stdout

    result = subprocess.run(
        [str(KICAD_PYTHON), "-c", inspect, str(output)],
        cwd=REPO,
        text=True,
        capture_output=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    audit = json.loads(result.stdout[result.stdout.index("{"):])
    assert audit == {
        "zones": 54,
        "unnamed": 0,
        "no_net": 0,
        "non_external": 0,
        "names_unique": True,
    }
