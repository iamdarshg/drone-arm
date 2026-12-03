# ESC power r6: isolated DGND candidate review

Source is the exact `boards/esc-power/revc8_r6_4mil.kicad_pcb` at `0ae0f27fb92719c4caad959f0f5ec486cf485266`, Git blob `66d2a38d654642c61d494595dad0dd7b2d7eabd6`. The recipe refuses any different board, project or paired custom rules; it handles LF and CRLF checkouts. It never edits the source.

```sh
python boards/esc-power/review/replay_r6_dgnd.py boards/esc-power/revc8_r6_4mil.kicad_pcb /path/to/new-scratch
```

Open the scratch `candidate.kicad_pcb` in the corresponding KiCad project, refill the zones, save and run native DRC. Compare against a separately refilled unmodified baseline with the same project rules. The candidate is for engineering review, not for ordering.

| Native KiCad | Baseline opens | Candidate opens | Errors | Other checks |
|---|---:|---:|---:|---|
| 9.0.7 with exact project | 47 | 45 | 0 → 0 | No reported rows in that run |
| 10.0.8 with `--severity-all` | 47 | 45 | 0 → 0 | Same 48 library-footprint warnings |

The 9.0.7 baseline and candidate were also reviewed component by component: only DGND open count changes, 7 to 5. Exactly two through-vias are added. All 3,540 tracks, 224 footprint blocks, 214 net definitions and 39 zone definitions are unchanged. Native fill changed existing fill geometry on two zones, not their definitions. The local r50 experiment's three sub-4-mil trace changes are deliberately excluded. The active Copperline job has not been changed.

Unresolved: 45 openings on this power candidate, matching design-of-record schematic, and complete fabrication and assembly review. Console is separate. No release implied.
