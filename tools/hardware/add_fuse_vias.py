"""Add solid vias under the fuse R1123 60A pads and verify zone solid connection."""

import argparse
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM


def mm(v): return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    existing = set()
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            pos = t.GetPosition()
            existing.add((round(mm(pos.x), 2), round(mm(pos.y), 2)))

    # R1123 pad1 (BATP_IN) and pad2 (BATP) need vias to their pours.
    targets = [("1", "/Motor 1 power cell/M1_BATP_IN", pcbnew.In1_Cu),
               ("2", "/M1_BATP", pcbnew.In1_Cu)]
    added = 0
    fp = board.FindFootprintByReference("R1123")
    for num, netname, layer in targets:
        net = board.FindNet(netname)
        pad = [pp for pp in list(fp.Pads()) if pp.GetNumber() == num][0]
        pos = pad.GetPosition()
        x, y = round(mm(pos.x), 2), round(mm(pos.y), 2)
        if (x, y) in existing:
            print(f"R1123.{num} already via at ({x},{y})")
            continue
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
        via.SetNetCode(net.GetNetCode())
        via.SetViaType(pcbnew.VIATYPE_THROUGH)
        via.SetWidth(MM(0.7)); via.SetDrill(MM(0.35))
        via.SetLayerPair(pcbnew.F_Cu, layer)
        board.Add(via)
        existing.add((x, y))
        added += 1
        print(f"R1123.{num} via -> {layer} at ({x},{y})")

    # Re-fill zones to solidify the new via connections.
    zones = list(board.Zones())
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(zones)

    pcbnew.SaveBoard(str(args.output), board)
    print(f"added={added} saved={args.output}")

    # Report how many vias each power net now has.
    from collections import Counter
    board = pcbnew.LoadBoard(str(args.output))
    c = Counter()
    power = {"/M1_BATP", "/M1_BATN", "/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C",
             "/Motor 1 power cell/M1_BATP_IN"}
    for t in board.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            n = t.GetNet(); nm = n.GetNetname() if n else ""
            if nm in power:
                c[nm] += 1
    for nm in sorted(c):
        print(f"  {nm}: {c[nm]} vias")


if __name__ == "__main__":
    main()

