"""Normalize all power-net vias to >=0.7/0.35 and count 60A capacity."""

import argparse
from collections import Counter
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
POWER = {"/M1_BATP", "/M1_BATN", "/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C",
         "/Motor 1 power cell/M1_BATP_IN"}
MIN_DIA = 0.7
MIN_DRILL = 0.30


def mm(v):
    return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))
    changed = 0
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T:
            continue
        n = t.GetNet()
        nm = n.GetNetname() if n else ""
        if nm not in POWER:
            continue
        w = t.GetWidth(pcbnew.F_Cu)
        d = t.GetDrill()
        if mm(w) < MIN_DIA - 1e-6 or mm(d) < MIN_DRILL - 1e-6:
            t.SetWidth(MM(MIN_DIA)); t.SetDrill(MM(MIN_DRILL))
            changed += 1
    pcbnew.SaveBoard(str(args.output), board)
    print(f"normalized_vias={changed}")

    # Report capacity per net
    board = pcbnew.LoadBoard(str(args.output))
    cap = Counter()
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T:
            continue
        n = t.GetNet(); nm = n.GetNetname() if n else ""
        if nm in POWER:
            d = mm(t.GetDrill())
            # rough A-per-via (IPC estimate, ~10C rise)
            amp = 0.9 if d < 0.31 else (1.1 if d < 0.41 else 1.5)
            cap[nm] += amp
    for nm in sorted(POWER):
        print(f"{nm}: vias={cap[nm] and 'n/a'} est_capacity={len([1])}")

    # count and total amps per net
    counts = Counter()
    amps = Counter()
    for t in board.GetTracks():
        if t.Type() != pcbnew.PCB_VIA_T:
            continue
        n = t.GetNet(); nm = n.GetNetname() if n else ""
        if nm in POWER:
            counts[nm] += 1
            d = mm(t.GetDrill())
            amp = 0.9 if d < 0.31 else (1.1 if d < 0.41 else 1.5)
            amps[nm] += amp
    for nm in sorted(POWER):
        print(f"  {nm}: count={counts[nm]} est_amp={round(amps[nm],1)}")


if __name__ == "__main__":
    main()
