#!/usr/bin/env python3
"""Combine independently optimized ESC controller and power placements."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from prepare_quilter_upload import schematic_groups


def copy_placement(source, target) -> None:
    target.SetPosition(source.GetPosition())
    target.SetOrientation(source.GetOrientation())
    source_pads = {str(pad.GetNumber()): pad for pad in source.Pads()}
    target_pads = {str(pad.GetNumber()): pad for pad in target.Pads()}
    for number, source_pad in source_pads.items():
        target_pad = target_pads[number]
        target_pad.SetPosition(source_pad.GetPosition())
        target_pad.SetOrientation(source_pad.GetOrientation())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("base", type=Path)
    parser.add_argument("controller_source", type=Path)
    parser.add_argument("power_source", type=Path)
    parser.add_argument("netlist", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.base))
    controller = pcbnew.LoadBoard(str(args.controller_source))
    power = pcbnew.LoadBoard(str(args.power_source))
    groups, _ = schematic_groups(args.netlist)
    destination = {fp.GetReference(): fp for fp in board.GetFootprints()}
    sources = {
        "controller": {fp.GetReference(): fp for fp in controller.GetFootprints()},
        "power": {fp.GetReference(): fp for fp in power.GetFootprints()},
    }
    counts = {"controller": 0, "power": 0}
    for reference, group in groups.items():
        if group not in sources or reference not in destination:
            continue
        copy_placement(sources[group][reference], destination[reference])
        counts[group] += 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"controller_footprints={counts['controller']} power_footprints={counts['power']}")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
