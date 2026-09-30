"""Known exact MPNs should carry their manufacturer into PCBA BOM exports."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path


REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "tools/hardware/export_rev_b_bom.py"
SPEC = importlib.util.spec_from_file_location("export_rev_b_bom", SCRIPT)
assert SPEC and SPEC.loader
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def test_known_exact_mpn_fills_manufacturer_name(tmp_path: Path):
    netlist = tmp_path / "board.xml"
    netlist.write_text(
        """<export><components><comp ref="U1">
          <value>MCP2518FD-H/QBB</value><footprint>QFN</footprint>
          <fields><field name="Manufacturer">Commodity / unspecified</field>
          <field name="MPN">MCP2518FD-H/QBB</field></fields>
        </comp></components></export>""",
        encoding="utf-8",
    )
    row = MODULE.grouped_rows("Main", netlist)[0]
    assert row["Manufacturer"] == "Microchip"
    assert row["MPN"] == "MCP2518FD-H/QBB"


def test_unknown_part_keeps_placeholder_for_manual_sourcing(tmp_path: Path):
    netlist = tmp_path / "board.xml"
    netlist.write_text(
        """<export><components><comp ref="J1">
          <value>Connector</value><footprint>Connector_Custom</footprint>
          <fields><field name="Manufacturer">Commodity / unspecified</field>
          <field name="MPN">Connector</field></fields>
        </comp></components></export>""",
        encoding="utf-8",
    )
    row = MODULE.grouped_rows("Main", netlist)[0]
    assert row["Manufacturer"] == "Commodity / unspecified"
