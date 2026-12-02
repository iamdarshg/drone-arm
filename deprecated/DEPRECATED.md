# Deprecated boards

**DEPRECATED — historical reference only; do not fabricate.**

These layouts are kept for provenance only. They are **not** the design of record and must
not be ordered or sent to any fab house. The focus boards live under `boards/` and
`hardware/main/`.

| deprecated file | last upstream commit | blob at that commit | replaced by |
|---|---|---|---|
| `deprecated/hardware/esc/esc/esc.kicad_pcb` | `53c71aa` (2026-11-05) | `6f179a6` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/esc/rev_b/esc_rev_b.kicad_pcb` | `53c71aa` (2026-11-05) | `8be2c71` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/esc/rev_b/quilter_upload/esc_rev_b.kicad_pcb` | `53c71aa` (2026-11-05) | `8aea562` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/esc/rev_b/quilter_upload_freerouting_bestpass_800mb_servicefixed_pins_onboard/esc_rev_b.before_hand_power_replicate.kicad_pcb` | `53c71aa` (2026-11-05) | `fcc4000` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/esc/rev_b/quilter_upload_freerouting_bestpass_800mb_servicefixed_pins_onboard/esc_rev_b.kicad_pcb` | `53c71aa` (2026-11-05) | `feb5b6b` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/esc/rev_b/reports/esc_165mm_usb_reconciled.kicad_pcb` | `53c71aa` (2026-11-05) | `8aea562` | `boards/esc-console/r49_4mil.kicad_pcb` + `boards/esc-power/revc8_r6_4mil.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b.kicad_pcb` | `53c71aa` (2026-11-05) | `8344727` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_completed.kicad_pcb` | `53c71aa` (2026-11-05) | `e053f72` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_final.before_diff_pair_ripup.kicad_pcb` | `53c71aa` (2026-11-05) | `cf1ed05` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_final.kicad_pcb` | `53c71aa` (2026-11-05) | `f649d7f` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_routed.kicad_pcb` | `53c71aa` (2026-11-05) | `6d4df4f` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_routed_clean.kicad_pcb` | `53c71aa` (2026-11-05) | `0fa86f0` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_routed_iter2_filled.kicad_pcb` | `53c71aa` (2026-11-05) | `09dfa42` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/main_rev_b_shortfix.kicad_pcb` | `53c71aa` (2026-11-05) | `fdd00b6` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/reports/rf_gpio2_route_20261103/prep.kicad_pcb` | `53c71aa` (2026-11-05) | `260ceed` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/reports/rf_mosi_route_20261103/baseline.kicad_pcb` | `53c71aa` (2026-11-05) | `7c4c7e6` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/reports/rf_mosi_route_20261103/candidate.kicad_pcb` | `53c71aa` (2026-11-05) | `8344727` | `hardware/main/main.kicad_pcb` |
| `deprecated/hardware/main/rev_b/reports/rf_mosi_route_20261103/source.kicad_pcb` | `53c71aa` (2026-11-05) | `01af33f` | `hardware/main/main.kicad_pcb` |

Each file was moved here unchanged by commit `4afc195` ("reconcile Drone Arm to its three
permitted boards", 2026-12-01), so its bytes are identical to the pre-move version and the
commit history is intact. The `blob` column is the git object id of the file as it stood at
`53c71aa`, the last commit in which it sat at its original path; `git show 53c71aa:<path
without the deprecated/ prefix>` still reproduces it. Nothing was deleted.

No fabrication package is archived in this directory: there are no Gerber, Excellon or zip
artefacts under `deprecated/`. The only fabrication outputs in this repository are the
current ones beside each board of record.

## The three current boards

| board | path | replaced |
|---|---|---|
| flight-control / arm | `hardware/main/main.kicad_pcb` | all 12 `hardware/main/**` layouts below |
| ESC console | `boards/esc-console/r49_4mil.kicad_pcb` | all 6 `hardware/esc/**` layouts below |
| ESC power | `boards/esc-power/revc8_r6_4mil.kicad_pcb` | the same 6 `hardware/esc/**` layouts; that directory held both supplies |

`rev_b` layouts were superseded by the current arm board rather than by each other's
successor within the same revision series, so the whole series is deprecated together.
