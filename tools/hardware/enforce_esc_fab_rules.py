#!/usr/bin/env python3
"""Enforce conservative JLCPCB/PCBWay limits for the high-copper ESC."""

from pathlib import Path
import sys

import pcbnew


MM = 1_000_000


def main() -> None:
    board_path = Path(sys.argv[1])
    board = pcbnew.LoadBoard(str(board_path))
    settings = board.GetDesignSettings()
    settings.m_MinClearance = round(0.30 * MM)
    settings.m_TrackMinWidth = round(0.30 * MM)
    settings.m_HoleClearance = round(0.30 * MM)
    settings.m_CopperEdgeClearance = max(
        settings.m_CopperEdgeClearance, round(0.50 * MM)
    )
    settings.m_MinThroughDrill = max(settings.m_MinThroughDrill, round(0.20 * MM))
    settings.m_ViasMinSize = max(settings.m_ViasMinSize, round(0.60 * MM))
    settings.m_ViasMinAnnularWidth = max(
        settings.m_ViasMinAnnularWidth, round(0.20 * MM)
    )
    for netclass in board.GetAllNetClasses().values():
        netclass.SetClearance(max(netclass.GetClearance(), round(0.30 * MM)))
        netclass.SetTrackWidth(max(netclass.GetTrackWidth(), round(0.30 * MM)))
    pcbnew.SaveBoard(str(board_path), board)
    print('min_clearance_mm=0.30')
    print('min_track_width_mm=0.30')
    print('hole_clearance_mm=0.30')
    print('copper_edge_clearance_mm=0.50')
    print('min_drill_mm=0.20')
    print('min_via_diameter_mm=0.60')
    print('min_via_annular_width_mm=0.20')


if __name__ == '__main__':
    main()
