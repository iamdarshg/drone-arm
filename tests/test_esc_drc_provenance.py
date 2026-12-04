"""A DRC number is meaningless without the rule set it was scored against.

This test exists because of a concrete error in `ESC_CURRENT_CEILING.md`. revc8
was quoted at 278 violations, which is what `kicad-cli pcb drc` returns on the
`.kicad_pcb` **alone** -- no `.kicad_pro`, no `.kicad_dru`. With the board's own
rule set (0.250 mm 4 oz) the same file scores 575. The bare-file number was real
and 297 violations too low, and it flattered the board.

So the document must state, for every board it quotes, which files were present
when the number was taken. These tests hold that line: they check the claim is
present and internally consistent, and they demonstrate the three-way split on
the revc8 board if and only if its rule files are reachable.

The live DRC runs live in `tools/hardware/drc_board.py`; these tests do not
re-run a 4-second-per-board DRC on every `pytest` invocation, but they do fail if
the document stops saying what the numbers were scored against.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
DOC = REPO / "docs/hardware/ESC_CURRENT_CEILING.md"
DRC_TOOL = REPO / "tools/hardware/drc_board.py"

# Recorded revc8 evidence, outside this repository. Absence is a skip, not a pass:
# the point of these checks is that the numbers in the document were measured.
REVC8_DIR = Path(r"D:\ep-audit-evidence\esc-power-eng\drc\REVC_s203")


def _drc_section() -> str:
    text = DOC.read_text(encoding="utf-8")
    idx = text.find("| board | scored against |")
    assert idx >= 0, "the DRC table no longer says what it was scored against"
    return text[idx : idx + 3000]


def test_drc_table_names_the_rule_set_per_board():
    """The defect was an unstated rule set. It must be stated."""
    section = _drc_section()
    assert ".kicad_pro" in section, "the rule set must be named, not implied"
    # revc8 specifically needs the extra-rules file named.
    assert ".kicad_dru" in section, "revc8's extra rules file must be named"


def test_bare_file_score_is_identified_as_such():
    """278 must appear explained as the bare-file number, never as the record."""
    text = DOC.read_text(encoding="utf-8")
    if "278" not in text:
        pytest.skip("the document no longer quotes a bare-file score")
    idx = text.find("278")
    window = text[max(0, idx - 900) : idx + 900]
    assert "bare" in window.lower(), (
        "278 appears without being identified as the bare-file score; that is "
        "how it was previously mistaken for the board's real violation count"
    )


def test_the_corrected_revc8_number_is_present():
    """575/166 is what the record rule set returns; it must be the quoted value."""
    text = DOC.read_text(encoding="utf-8")
    assert "575" in text, "the project-scored revc8 count is missing"
    assert "166" in text, "the revc8 unconnected count is missing"


def test_the_drc_tool_exists_and_is_runnable():
    """The claim 're-run this pass' must be backed by a shipped, runnable tool."""
    assert DRC_TOOL.is_file(), f"missing DRC driver: {DRC_TOOL}"
    result = subprocess.run(
        [sys.executable, str(DRC_TOOL), "--help"],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, f"DRC tool --help failed:\n{result.stderr[-800:]}"


@pytest.mark.skipif(
    not (REVC8_DIR / "board.kicad_pcb").is_file(),
    reason="record revc8 board not present on this host",
)
def test_revc8_three_way_split_reproduces():
    """278 (bare) / 945 (pro) / 575 (pro + dru) on one board file.

    This is the measurement that corrected the document. It is skipped when the
    board is not on the host, because the board is not tracked in this repo.
    """
    result = subprocess.run(
        [sys.executable, str(DRC_TOOL), "--board", str(REVC8_DIR / "board.kicad_pcb")],
        capture_output=True,
        text=True,
        timeout=600,
    )
    assert result.returncode == 0, f"DRC tool failed:\n{result.stderr[-2000:]}"
    data = json.loads(result.stdout)
    got = data["by_fileset"]

    # 278 and 575 are stable 5-of-5. board+pro is NOT: clearance jitters between
    # 468 and 470 violations, giving 945/946/947 across runs, so it is asserted as
    # a range. Pinning it to a single value would make this test flaky and would
    # encode false precision about a number KiCad does not produce deterministically.
    assert got["bare"]["violations"] == 278, got["bare"]
    assert 945 <= got["board+pro"]["violations"] <= 947, got["board+pro"]
    assert got["board+pro+dru"]["violations"] == 575, got["board+pro+dru"]
    for key in ("bare", "board+pro", "board+pro+dru"):
        assert got[key]["unconnected"] == 166, (key, got[key])
