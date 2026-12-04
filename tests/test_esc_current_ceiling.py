"""The figures in docs/hardware/ESC_CURRENT_CEILING.md must reproduce.

The document quotes junction temperatures, current ceilings and cooling-area
requirements for the three six-motor ESC boards. Those are load-bearing claims:
they decide whether a 400-450 A requirement is reachable at all, and a reader
cannot sanity-check a 9x switching-loss bracket in their head.

`tools/hardware/audit_esc_current_ceiling.py` parses the document, recomputes
every quoted value with different algorithms (closed form vs fixed point vs
bisection) and exits non-zero on the first mismatch. This test runs that audit
so a stale number fails the suite like any other regression.

Two failure modes are guarded specifically:

1. A document that still matches its own model but no longer parses (a reflowed
   table, a changed heading) would make the audit compare zero rows and report
   success. The audit asserts row counts per table and fails loudly, and this
   test additionally requires a minimum number of checks to have run.
2. The audit silently not running (bad path, import error) is reported as a
   test error rather than a skip.
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
DOC = REPO / "docs/hardware/ESC_CURRENT_CEILING.md"
AUDIT = REPO / "tools/hardware/audit_esc_current_ceiling.py"

# The audit currently emits 183 comparisons. Require most of them: if a table
# stops parsing the count collapses, and a collapsed count must not pass.
MIN_CHECKS = 150


def _run() -> subprocess.CompletedProcess[str]:
    assert DOC.is_file(), f"deliverable missing: {DOC}"
    assert AUDIT.is_file(), f"auditor missing: {AUDIT}"
    return subprocess.run(
        [sys.executable, str(AUDIT)],
        capture_output=True,
        text=True,
        cwd=REPO,
        timeout=300,
    )


def test_audit_passes_on_committed_document():
    result = _run()
    assert result.returncode == 0, (
        "ESC_CURRENT_CEILING.md no longer reproduces.\n"
        f"stdout tail:\n{result.stdout[-3000:]}\n"
        f"stderr tail:\n{result.stderr[-2000:]}"
    )
    assert "ALL DOC FIGURES REPRODUCE" in result.stdout


def test_audit_actually_compared_enough_rows():
    """A green audit over zero rows is not evidence."""
    result = _run()
    oks = len(re.findall(r"\sok\s*$", result.stdout, flags=re.MULTILINE))
    assert oks >= MIN_CHECKS, (
        f"audit only compared {oks} values (expected >= {MIN_CHECKS}). "
        "A table may have stopped parsing -- check the row-count assertions."
    )


def test_document_still_carries_its_key_conclusions():
    """Guard the prose, not just the arithmetic.

    The numbers can be right while the sentence drawing the conclusion from
    them has been edited away. These are the claims a reader acts on.
    """
    text = DOC.read_text(encoding="utf-8")

    # The requirement the whole document is answering.
    assert "400" in text and "450" in text

    # The honest bottom line: no board reaches it as built.
    assert "as built" in text.lower()

    # Paralleling does not fix the switching loss -- the least intuitive result.
    assert "n" in text and "cancel" in text.lower()

    # The cooling requirement, and that it is the binding constraint.
    assert "K/W" in text or "kW" in text.lower()

    # The retracted figures must stay identified as retracted.
    assert "415" in text and "534" in text
    assert "retract" in text.lower()


# Every table the audit parses by header. If one of these is reworded the audit
# stops finding rows, so naming them here turns that into a precise failure
# instead of a mysterious count assertion.
PARSED_TABLE_HEADERS = [
    "| board | worst phase node | ceiling at 150 °C, still air | best-case Tj @425 A |",
    "| change | cost | Tj @425 A (LOW / HIGH) | verdict |",
    "| corner | t_edge | P_sw | share of device loss |",
    "| t_edge | basis | ceiling on `esc_esc` | vs the 400 A floor |",
    "| term | LOW | MID | HIGH |",
    "| f_sw | Tj LOW | Tj HIGH |",
    "| corner | P_dev | P_board | θ_max | h needed on 0.20 m² |",
    "| cooling path | θ_sink | Tj LOW | Tj HIGH |",
    "| extrusion (fin area estimate) | area | h=25 | h=40 | h=60 |",
    "| board outline | 36 devices | 72 devices |",
    "| n per position | Tj @425 A, worst phase node, LOW corner | HIGH corner |",
]

# Tables deliberately NOT recomputed, each with the reason. These are records or
# citations, not model outputs, so re-deriving them would mean inventing a second
# source of truth. Listing them explicitly means a new table cannot slip in
# un-gated without someone deciding which side of this line it belongs on.
NOT_GATED = {
    "| figure | value | window |": "datasheet charge definitions, quoted not derived",
    "| check | recomputed | report |": "cross-check against REPORT.md's own arithmetic",
    "| n per position | conduction per device | conduction, total | switching per device (edge) | **switching, total (edge)** | + Qoss total | true switching total |":
        "printed by the audit's parallel-invariance block, but the row shape is "
        "wide enough that header-keyed parsing is brittle; the same quantities "
        "are gated through the paralleling Tj table instead",
    "| board | scored against | violations | unconnected |":
        "live kicad-cli DRC, re-run this pass per board from an isolated copy; "
        "the rule set each board is scored against is named in the table itself "
        "because revc8 was once quoted at its bare-file score",
    "| files present | violations | unconnected |":
        "the three-way demonstration that 278 is the bare-file score",
    "| claim | produced by |": "the provenance table itself",
}


@pytest.mark.parametrize("row_marker", PARSED_TABLE_HEADERS)
def test_named_tables_are_present(row_marker: str):
    """Name the tables the audit parses, so removing one is a clear failure."""
    text = DOC.read_text(encoding="utf-8")
    assert row_marker in text, f"table header missing, audit would under-parse: {row_marker!r}"


def test_table_header_inventory_is_complete():
    """Every markdown table is either gated or explicitly exempted with a reason.

    A new table added without touching either list would be unverified prose, so
    it fails here rather than sitting in the document looking authoritative.
    """
    lines = DOC.read_text(encoding="utf-8").splitlines()
    found = []
    for i, line in enumerate(lines[:-1]):
        if line.startswith("|") and re.fullmatch(r"\|[\s\-:|]+\|", lines[i + 1] or ""):
            found.append(line)

    known = set(PARSED_TABLE_HEADERS) | set(NOT_GATED)
    unknown = [h for h in found if h not in known]
    assert not unknown, (
        "the document has tables neither gated nor exempted:\n  "
        + "\n  ".join(unknown)
        + "\nGate them in the audit and add to PARSED_TABLE_HEADERS, or add to "
        "NOT_GATED with the reason they are a record rather than a model output."
    )

    # And the reverse: a header listed as gated must still exist in the document,
    # otherwise this list slowly rots into fiction.
    text = "\n".join(lines)
    stale = [h for h in PARSED_TABLE_HEADERS if h not in text]
    assert not stale, (
        "PARSED_TABLE_HEADERS lists tables that are no longer in the document:\n  "
        + "\n  ".join(stale)
    )
    stale_exempt = [h for h in NOT_GATED if h not in text]
    assert not stale_exempt, (
        "NOT_GATED lists tables that are no longer in the document:\n  "
        + "\n  ".join(stale_exempt)
    )
