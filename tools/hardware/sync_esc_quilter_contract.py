#!/usr/bin/env python3
"""Synchronize parser-facing PCB metadata with a freshly exported KiCad netlist."""

from __future__ import annotations

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import pcbnew


def contract(netlist: Path):
    root = ET.parse(netlist).getroot()
    library_pins = {
        (part.attrib.get("lib", ""), part.attrib.get("part", "")):
            {pin.attrib["num"] for pin in part.findall("./pins/pin")}
        for part in root.findall("./libparts/libpart")
    }
    components = {}
    for component in root.findall("./components/comp"):
        reference = component.attrib["ref"]
        if reference.startswith("#"):
            continue
        sheet = component.find("sheetpath")
        sheet_path = sheet.attrib.get("tstamps", "/").rstrip("/") if sheet is not None else ""
        source = component.find("libsource")
        library_key = (source.attrib.get("lib", ""), source.attrib.get("part", ""))
        components[reference] = {
            "footprint": component.findtext("footprint", "").strip(),
            "path": f"{sheet_path}/{component.findtext('tstamps', '').strip()}",
            "pins": library_pins[library_key],
        }
    pin_nets = {}
    for net in root.findall("./nets/net"):
        name = net.attrib["name"]
        if name.startswith("unconnected-("):
            name = name.replace("/", "{slash}")
        for node in net.findall("node"):
            pin_nets[(node.attrib["ref"], node.attrib["pin"])] = name
    return components, pin_nets


def get_or_add_net(board: pcbnew.BOARD, name: str) -> pcbnew.NETINFO_ITEM:
    net = board.FindNet(name)
    if net is None:
        net = pcbnew.NETINFO_ITEM(board, name)
        board.Add(net)
    return net


def synchronize(source: Path, netlist: Path, output: Path) -> dict[str, int]:
    board = pcbnew.LoadBoard(str(source))
    components, pin_nets = contract(netlist)
    footprints = {fp.GetReference(): fp for fp in board.GetFootprints()}
    missing = sorted(set(components) - set(footprints))
    stale = sorted(set(footprints) - set(components))
    if missing or stale:
        raise RuntimeError(f"reference mismatch: missing={missing} stale={stale}")

    footprint_ids_updated = 0
    paths_updated = 0
    pad_nets_updated = 0
    for reference, fp in footprints.items():
        expected = components[reference]
        actual_pins = {pad.GetNumber() for pad in fp.Pads() if pad.GetNumber()}
        if actual_pins != expected["pins"]:
            raise RuntimeError(
                f"pin-set mismatch for {reference}: "
                f"board={sorted(actual_pins)} schematic={sorted(expected['pins'])}"
            )

        footprint_id = expected["footprint"]
        if fp.GetFPIDAsString() != footprint_id:
            library, name = footprint_id.split(":", 1)
            fp.SetFPID(pcbnew.LIB_ID(library, name))
            footprint_ids_updated += 1

        if fp.GetPath().AsString() != expected["path"]:
            fp.SetPath(pcbnew.KIID_PATH(expected["path"]))
            paths_updated += 1

        for pad in fp.Pads():
            if not pad.GetNumber():
                continue
            key = (reference, pad.GetNumber())
            if key not in pin_nets:
                raise RuntimeError(f"schematic netlist has no net for {reference}.{pad.GetNumber()}")
            expected_net = pin_nets[key]
            if str(pad.GetNetname()) != expected_net:
                pad.SetNet(get_or_add_net(board, expected_net))
                pad_nets_updated += 1

    output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(output), board)
    return {
        "footprint_ids_updated": footprint_ids_updated,
        "paths_updated": paths_updated,
        "pad_nets_updated": pad_nets_updated,
        "footprints": len(footprints),
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--netlist", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = synchronize(args.source, args.netlist, args.output)
    for key, value in report.items():
        print(f"{key}={value}")
    print(f"saved={args.output}")


if __name__ == "__main__":
    main()
