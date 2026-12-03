"""Prepare the verified two-via ESC power r6 review candidate, not fab output."""

import argparse
import hashlib
from pathlib import Path

BOARD_SHA = "4efdd80ab741cf767e6a682e0b64f9e7edfb6fc8590370eae04763cc2661bc6e"
PROJECT_SHA = "a2e6b9bee027b7e967cb7edd191c20043232726b7cfa83061e26b9de6202ff1c"
ADD = b'''\t(via (at 21.586 94.118) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 97) (uuid "32b6ebd6-6db2-4a80-8f7d-86c6656c7cee"))
\t(via (at 65.086 94.118) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 97) (uuid "708edee0-49dc-4844-b03d-129a157fd7ff"))
'''


def checked(path, expected):
    data = path.read_bytes().replace(b"\r\n", b"\n")
    actual = hashlib.sha256(data).hexdigest()
    if actual != expected:
        raise ValueError(f"{path.name} hash {actual} != reviewed {expected}")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Reviewed revc8_r6_4mil.kicad_pcb")
    parser.add_argument("output", type=Path, help="New, non-existent scratch directory")
    args = parser.parse_args()
    if args.source.name != "revc8_r6_4mil.kicad_pcb":
        parser.error("source must have the exact reviewed board basename")
    board = checked(args.source, BOARD_SHA)
    project = checked(args.source.with_suffix(".kicad_pro"), PROJECT_SHA)
    if args.source.with_suffix(".kicad_dru").exists():
        parser.error("reviewed source had no paired .kicad_dru; recheck rules")
    end = board.rfind(b"\n)")
    if (end < 0 or board[end:].strip() != b")" or b'(net 97 "DGND")' not in board):
        parser.error("unexpected board ending or DGND net identity")
    if any(v in board for v in (b"32b6ebd6-6db2-4a80-8f7d-86c6656c7cee", b"708edee0-49dc-4844-b03d-129a157fd7ff")):
        parser.error("replay UUIDs already present")
    args.output.mkdir(exist_ok=False)
    dst = args.output / "candidate.kicad_pcb"
    dst.write_bytes(board[:end + 1] + ADD + board[end + 1:])
    dst.with_suffix(".kicad_pro").write_bytes(project)
    print(f"{dst}: inserted two DGND vias only; refill zones and run native DRC before review.")


if __name__ == "__main__":
    main()
