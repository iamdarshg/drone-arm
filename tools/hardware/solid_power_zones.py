"""Set power zones to SOLID pad connection, refill, and render for inspection."""

import argparse
import math
from pathlib import Path
import pcbnew

MM = pcbnew.FromMM
POWER = {"/M1_BATP", "/M1_BATN", "/M1_PHASE_A", "/M1_PHASE_B", "/M1_PHASE_C"}


def mm(v): return pcbnew.ToMM(v)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("input", type=Path); p.add_argument("output", type=Path)
    args = p.parse_args()
    board = pcbnew.LoadBoard(str(args.input))

    zones = list(board.Zones())
    for z in zones:
        n = board.FindNet(z.GetNetCode())
        nm = n.GetNetname() if n else "?"
        if nm not in POWER:
            continue
        # 3 = SOLID pad connection (full copper, no thermal spokes)
        z.SetPadConnection(3)
        print(f"{nm}: padconn thermal->solid (3)")

    # Re-fill all zones so the thermal reliefs are regenerated as solid.
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(zones)
    print("refilled")

    pcbnew.SaveBoard(str(args.output), board)
    print(f"saved={args.output}")

    # Confirm readback
    board = pcbnew.LoadBoard(str(args.output))
    for z in board.Zones():
        n = board.FindNet(z.GetNetCode())
        nm = n.GetNetname() if n else "?"
        if nm in POWER:
            print(f"  {nm}: padconn={z.GetPadConnection()}")

    # Render F.Cu + inner copper to see the solid connection.
    import subprocess
    subprocess.run([
        "C:/Program Files/KiCad/9.0/bin/kicad-cli.exe", "pcb", "render",
        "--output", str(args.output.with_suffix(".png")),
        "--width", "1600", "--height", "1200", "--side", "top",
        "--background", "opaque", "--quality", "high", str(args.output)
    ], check=False)


if __name__ == "__main__":
    main()

