"""Run kicad-cli DRC on a board and report the score against each rule set.

The point of this tool is that a DRC violation count is not a property of a board
file. KiCad grades a `.kicad_pcb` against whatever `.kicad_pro` and `.kicad_dru`
sit beside it, and against its built-in defaults when neither is present. The same
bytes can therefore produce very different counts:

    board.kicad_pcb alone                     278 violations
    + board.kicad_pro                         945
    + board.kicad_pro + board.kicad_dru       575

Quoting one of those as "the DRC count" without saying which is how revc8 came to
be described as having 278 violations when its own rule set says 575.

Usage:

    python tools/hardware/drc_board.py --board path/to/board.kicad_pcb
    python tools/hardware/drc_board.py --board ... --fileset board+pro
    python tools/hardware/drc_board.py --board ... --repeat-check 3

Output is JSON on stdout: for each fileset, the violation and unconnected counts,
plus the rule files that were actually present. Nothing is written next to the
source board: each fileset is assembled in a temporary directory, because KiCad
would otherwise pick up rule files next to the input and the whole measurement
would collapse into "whatever happens to be on disk".

Exit codes: 0 ok, 2 the board could not be found or DRC produced no report.
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

KICAD_CLI = Path(r"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe")

# fileset name -> (include .kicad_pro, include .kicad_dru)
FILESETS = {
    "bare": (False, False),
    "board+pro": (True, False),
    "board+pro+dru": (True, True),
}


def _sibling(board: Path, ext: str) -> Path | None:
    """Return the sibling with this extension, matching the board's stem."""
    cand = board.with_suffix(ext)
    return cand if cand.is_file() else None


def _run_drc(stage: Path, board_name: str, timeout: int) -> dict:
    out = stage / "drc.json"
    cmd = [
        str(KICAD_CLI), "pcb", "drc",
        "--severity-all", "--format", "json", "--units", "mm",
        "-o", str(out), str(stage / board_name),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if not out.is_file():
        raise RuntimeError(
            f"DRC produced no report for {stage.name}: rc={proc.returncode}\n"
            f"stdout: {proc.stdout[-800:]}\nstderr: {proc.stderr[-800:]}"
        )
    data = json.loads(out.read_text(encoding="utf-8"))
    return {
        "violations": len(data.get("violations", [])),
        "unconnected": len(data.get("unconnected_items", [])),
        "kicad_version": data.get("kicad_version"),
        "files_scored": sorted(p.name for p in stage.iterdir() if p.name != "drc.json"),
        "rc": proc.returncode,
    }


def score(board: Path, filesets: list[str], timeout: int) -> dict:
    if not board.is_file():
        raise SystemExit(f"board not found: {board}")
    pro = _sibling(board, ".kicad_pro")
    dru = _sibling(board, ".kicad_dru")

    result: dict = {
        "board": str(board),
        "note": (
            "KiCad DRC is not deterministic at count level: identical bytes can "
            "report one more or one fewer violation depending on which "
            "representative object KiCad names for a defect. Use --repeat-check "
            "before quoting a count as a point value."
        ),
        "board_bytes": board.stat().st_size,
        "sibling_project": str(pro) if pro else None,
        "sibling_rules": str(dru) if dru else None,
        "by_fileset": {},
    }

    for name in filesets:
        want_pro, want_dru = FILESETS[name]
        stage = Path(tempfile.mkdtemp(prefix=f"drc_{name.replace('+', '_')}_"))
        try:
            # Constant filename so KiCad resolves the project by stem, not by path.
            shutil.copy2(board, stage / "board.kicad_pcb")
            if want_pro:
                if pro is None:
                    result["by_fileset"][name] = {"error": "no .kicad_pro beside board"}
                    continue
                shutil.copy2(pro, stage / "board.kicad_pro")
            if want_dru:
                if dru is None:
                    result["by_fileset"][name] = {"error": "no .kicad_dru beside board"}
                    continue
                shutil.copy2(dru, stage / "board.kicad_dru")
            result["by_fileset"][name] = _run_drc(stage, "board.kicad_pcb", timeout)
        finally:
            shutil.rmtree(stage, ignore_errors=True)

    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", required=True, type=Path)
    ap.add_argument("--fileset", action="append", choices=sorted(FILESETS),
                    help="restrict to these filesets (default: all)")
    ap.add_argument("--timeout", type=int, default=300)
    ap.add_argument("--repeat-check", type=int, default=0, metavar="N",
                    help="re-run the first fileset N times to show the count is stable")
    args = ap.parse_args(argv)

    if not KICAD_CLI.is_file():
        print(f"kicad-cli not found at {KICAD_CLI}", file=sys.stderr)
        return 2

    filesets = args.fileset or list(FILESETS)
    try:
        payload = score(args.board, filesets, args.timeout)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    if args.repeat_check > 0:
        first = filesets[0]
        runs = []
        for _ in range(args.repeat_check):
            one = score(args.board, [first], args.timeout)["by_fileset"][first]
            runs.append((one["violations"], one["unconnected"]))
        distinct = sorted(set(runs))
        payload["stability"] = {
            "fileset": first,
            "runs": runs,
            "distinct": [list(d) for d in distinct],
            "stable": len(distinct) == 1,
            "verdict": (
                "stable" if len(distinct) == 1 else
                "UNSTABLE at count level -- quote a range, not a point: "
                + ", ".join("%d/%d" % d for d in distinct)
            ),
        }

    json.dump(payload, sys.stdout, indent=2)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
