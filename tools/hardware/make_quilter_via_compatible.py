#!/usr/bin/env python3
"""Create a Quilter-compatible copy by replacing blind vias with through vias."""

from __future__ import annotations

import argparse
from pathlib import Path
import re

import pcbnew


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--external-named-pours-only", action="store_true")
    args = parser.parse_args()

    board = pcbnew.LoadBoard(str(args.source))
    converted = 0
    for item in board.GetTracks():
        if not isinstance(item, pcbnew.PCB_VIA):
            continue
        if item.GetViaType() != pcbnew.VIATYPE_BLIND_BURIED:
            continue
        item.SetViaType(pcbnew.VIATYPE_THROUGH)
        item.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        converted += 1

    removed_zones = 0
    named_zones = 0
    if args.external_named_pours_only:
        rejected = []
        for zone in list(board.Zones()):
            layers = {
                layer
                for layer in range(pcbnew.PCB_LAYER_ID_COUNT)
                if zone.GetLayerSet().Contains(layer)
            }
            if zone.GetNetCode() <= 0 or not layers or not layers <= {pcbnew.F_Cu, pcbnew.B_Cu}:
                rejected.append(zone)
                continue
            layer = "F_Cu" if pcbnew.F_Cu in layers else "B_Cu"
            net = re.sub(r"[^A-Za-z0-9]+", "_", zone.GetNetname()).strip("_") or "NET"
            zone.SetZoneName(f"Q_{layer}_{net}_{named_zones + 1:03d}")
            named_zones += 1
        for zone in rejected:
            board.Remove(zone)
            removed_zones += 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"converted_blind_vias={converted}")
    if args.external_named_pours_only:
        print(f"removed_unsupported_zones={removed_zones}")
        print(f"named_external_zones={named_zones}")


if __name__ == "__main__":
    main()
