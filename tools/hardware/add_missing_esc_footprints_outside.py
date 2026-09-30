#!/usr/bin/env python3
"""Restore schematic-required ESC footprints outside Edge.Cuts without moving placed parts."""

from __future__ import annotations

import argparse
from pathlib import Path

import pcbnew


def net_by_name(board: pcbnew.BOARD, name: str):
    for key, value in board.GetNetsByName().items():
        if str(key) == name:
            return value
    raise KeyError(f"Target board is missing net {name!r}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("target", type=Path)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("references", nargs="+")
    args = parser.parse_args()

    target = pcbnew.LoadBoard(str(args.target))
    source = pcbnew.LoadBoard(str(args.source))
    target_refs = {fp.GetReference() for fp in target.GetFootprints()}
    source_refs = {fp.GetReference(): fp for fp in source.GetFootprints()}
    before = {
        fp.GetReference(): (
            fp.GetPosition().x,
            fp.GetPosition().y,
            fp.GetOrientationDegrees(),
        )
        for fp in target.GetFootprints()
    }

    restored = []
    for index, reference in enumerate(args.references):
        if reference in target_refs:
            continue
        source_fp = source_refs.get(reference)
        if source_fp is None:
            raise KeyError(f"Source board is missing {reference}")
        pad_nets = {
            str(pad.GetNumber()): str(pad.GetNetname()) for pad in source_fp.Pads()
        }
        clone = source_fp.Duplicate()
        clone.SetPosition(pcbnew.VECTOR2I_MM(172.0, 15.0 + index * 16.0))
        clone.SetOrientationDegrees(0.0)
        if clone.GetLayer() == pcbnew.B_Cu:
            clone.Flip(clone.GetPosition(), False)
        target.Add(clone)
        for pad in clone.Pads():
            name = pad_nets[str(pad.GetNumber())]
            if name:
                pad.SetNet(net_by_name(target, name))
        restored.append(reference)

    after = {
        fp.GetReference(): (
            fp.GetPosition().x,
            fp.GetPosition().y,
            fp.GetOrientationDegrees(),
        )
        for fp in target.GetFootprints()
        if fp.GetReference() in before
    }
    changed = sorted(reference for reference in before if before[reference] != after[reference])
    if changed:
        raise RuntimeError(f"Existing footprint positions changed: {changed}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), target)
    print(f"restored={len(restored)} refs={','.join(restored)}")
    print(f"existing_footprints_unchanged={len(before)}")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
