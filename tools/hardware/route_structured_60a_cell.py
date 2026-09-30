#!/usr/bin/env python3
"""Route and lock the load-current copper of the structured Motor 1 cell."""

from __future__ import annotations

import argparse
from pathlib import Path

import pcbnew


MM = pcbnew.FromMM


def point(x: float, y: float) -> pcbnew.VECTOR2I:
    return pcbnew.VECTOR2I(MM(x), MM(y))


def add_track(board, net, layer, width, points):
    for a, b in zip(points, points[1:]):
        track = pcbnew.PCB_TRACK(board)
        track.SetNet(net); track.SetLayer(layer); track.SetWidth(MM(width))
        track.SetStart(point(*a)); track.SetEnd(point(*b)); track.SetLocked(True)
        board.Add(track)


def add_via(board, net, x, y, diameter=0.8, drill=0.35):
    via = pcbnew.PCB_VIA(board)
    via.SetNet(net); via.SetPosition(point(x, y)); via.SetWidth(MM(diameter)); via.SetDrill(MM(drill))
    via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); via.SetLocked(True)
    board.Add(via)


def net(board, name):
    result = board.FindNet(name)
    if result is None:
        raise KeyError(name)
    return result


def pad_center(board, ref, number, largest=False):
    pads = [p for p in board.FindFootprintByReference(ref).Pads() if p.GetNumber() == number]
    if largest:
        pads.sort(key=lambda p: p.GetSizeX() * p.GetSizeY(), reverse=True)
    p = pads[0].GetPosition()
    return pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)


def tie_repeated_mosfet_pad(board, reference, number):
    """Join all same-number copper fingers to the exposed pad on F.Cu."""
    fp = board.FindFootprintByReference(reference)
    pads = [p for p in fp.Pads() if p.GetNumber() == number]
    target = max(pads, key=lambda p: p.GetSizeX() * p.GetSizeY())
    target_pos = (pcbnew.ToMM(target.GetPosition().x), pcbnew.ToMM(target.GetPosition().y))
    net_obj = target.GetNet()
    for pad in pads:
        p = (pcbnew.ToMM(pad.GetPosition().x), pcbnew.ToMM(pad.GetPosition().y))
        if p != target_pos:
            add_track(board, net_obj, pcbnew.F_Cu, 0.6, [p, target_pos])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path); parser.add_argument("output", type=Path)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    layers = [board.GetLayerID(name) for name in ("In1.Cu", "In2.Cu", "In3.Cu", "In4.Cu")]

    batp_in = net(board, "/Motor 1 power cell/M1_BATP_IN")
    batp = net(board, "/M1_BATP")
    batn = net(board, "/M1_BATN")

    for reference in ("Q1101", "Q1102", "Q1103", "Q1104", "Q1105", "Q1106"):
        tie_repeated_mosfet_pad(board, reference, "1")
        tie_repeated_mosfet_pad(board, reference, "9")

    # Input lug -> bus shunt, then a broad DC+ spine feeding all high-side drains.
    jplus = pad_center(board, "J1101", "1")
    bus_in = pad_center(board, "R1123", "1")
    bus_out = pad_center(board, "R1123", "2")
    add_track(board, batp_in, pcbnew.F_Cu, 3.0, [jplus, (jplus[0], bus_in[1]), bus_in])
    add_via(board, batp, *bus_out)
    high_drains = [pad_center(board, ref, "9", True) for ref in ("Q1101", "Q1103", "Q1105")]
    for p in high_drains: add_via(board, batp, *p, 1.0, 0.4)
    add_track(board, batp, layers[0], 4.0, [bus_out, (bus_out[0], 22.0), (high_drains[0][0], 22.0), high_drains[0]])
    add_track(board, batp, layers[0], 4.0, [(high_drains[0][0], 22.0), (high_drains[2][0], 22.0)])
    for p in high_drains[1:]: add_track(board, batp, layers[0], 4.0, [(p[0], 22.0), p])

    phase_rows = (
        ("A", "Q1101", "Q1102", "R1120", "1", layers[1], "/M1_PHASE_A", "/Motor 1 power cell/M1_SHA_I"),
        ("B", "Q1103", "Q1104", "R1121", "2", layers[2], "/M1_PHASE_B", "/Motor 1 power cell/M1_SHB_I"),
        ("C", "Q1105", "Q1106", "R1122", "3", layers[3], "/M1_PHASE_C", "/Motor 1 power cell/M1_SHC_I"),
    )
    shunt_returns = []
    for _, high, low, shunt, motor_pad, layer, phase_name, source_name in phase_rows:
        phase = net(board, phase_name); source = net(board, source_name)
        hs_source_pads = [p for p in board.FindFootprintByReference(high).Pads() if p.GetNumber() == "1"]
        # Five distributed source vias share current into the dedicated phase layer.
        selected = hs_source_pads
        for p in selected:
            pos = p.GetPosition(); add_via(board, phase, pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), 0.7, 0.3)
        source_points = [(pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)) for p in selected]
        hs = source_points[0]
        add_track(board, phase, layer, 1.0,
                  [(source_points[0][0], min(p[1] for p in source_points)),
                   (source_points[0][0], max(p[1] for p in source_points))])
        ld = pad_center(board, low, "9", True)
        add_via(board, phase, *ld, 1.0, 0.4)
        motor = pad_center(board, "J1102", motor_pad)
        bypass_x = ld[0] + (6.0 if motor_pad != "3" else -6.0)
        add_track(board, phase, layer, 4.0,
                  [hs, (hs[0], 38.0), (ld[0], 38.0), ld,
                   (bypass_x, 55.0), (bypass_x, 66.0), motor])

        low_source_pads = [p for p in board.FindFootprintByReference(low).Pads() if p.GetNumber() == "1"]
        source_start = low_source_pads[len(low_source_pads)//2].GetPosition()
        source_start = (pcbnew.ToMM(source_start.x), pcbnew.ToMM(source_start.y))
        shunt_in = pad_center(board, shunt, "1")
        add_track(board, source, pcbnew.F_Cu, 2.5, [source_start, (source_start[0], shunt_in[1]), shunt_in])
        shunt_out = pad_center(board, shunt, "2")
        add_via(board, batn, *shunt_out, 0.9, 0.35)
        shunt_returns.append(shunt_out)

    # DC- return stays on B.Cu and rises at the input lug, clear of motor PTH pads.
    jminus = pad_center(board, "J1101", "2")
    add_track(board, batn, pcbnew.B_Cu, 4.0, [shunt_returns[0], (shunt_returns[0][0], 59.0),
              (2.5, 59.0), (2.5, 16.0), (jminus[0], 16.0), jminus])
    for p in shunt_returns[1:]:
        add_track(board, batn, pcbnew.B_Cu, 4.0, [p, (p[0], 59.0), (2.5, 59.0)])

    # Lock the physical power stage as well as its routed copper.
    for fp in board.GetFootprints():
        if fp.IsLocked():
            fp.SetLocked(True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output} tracks={len(board.GetTracks())}")


if __name__ == "__main__":
    main()
