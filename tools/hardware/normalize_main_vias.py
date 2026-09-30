"""Normalize undersized vias on main.kicad_pcb to board-valid 0.6/0.3."""

import argparse
from pathlib import Path
import pcbnew


MM = pcbnew.FromMM
TARGET = {
    "GND": (0.55, 0.3),
    "Net-(IC4-PA_EN)": (0.55, 0.3),
    "Net-(IC4-HGM)": (0.55, 0.3),
    "Net-(IC4-LNA_EN)": (0.55, 0.3),
}


def via_diameter(via, layer):
    try:
        return via.GetWidth(layer)
    except Exception:
        return via.GetWidth()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    changed = []
    for track in board.GetTracks():
        if track.Type() != pcbnew.PCB_VIA_T:
            continue
        name = track.GetNet().GetNetname() if track.GetNet() else ""
        if name not in TARGET:
            continue
        dia, drill = TARGET[name]
        current_dia = via_diameter(track, pcbnew.F_Cu)
        current_drill = track.GetDrill()
        if pcbnew.ToMM(current_dia) < dia - 1e-6 or pcbnew.ToMM(current_drill) < drill - 1e-6:
            track.SetWidth(MM(dia))
            track.SetDrill(MM(drill))
            changed.append((name, round(pcbnew.ToMM(current_dia), 3), round(pcbnew.ToMM(current_drill), 3)))
    pcbnew.SaveBoard(str(args.output), board)
    print(f"changed={len(changed)} saved={args.output}")
    for row in changed:
        print(f"  {row[0]} {row[1]} raised to 0.6 over 0.3")


if __name__ == "__main__":
    main()
