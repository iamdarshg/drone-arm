# Rev-B Hardware Release Status

**Date:** 2026-09-29
**Branch:** `codex/esc-150mm-six-layer`
**KiCad CLI:** 9.0.7
**Release decision:** **HOLD — not safe to submit for fabrication or PCBA**

## Board outline and fresh DRC status

The flight-control board must remain at or below **140 × 100 mm**. The ESC
must remain at or below **150 × 150 mm**. Larger 165 × 165 mm and 170 × 160 mm
ESC experiments are not release candidates.

| Board file | SHA-256 | Unconnected items | DRC violations | Result |
|---|---|---:|---:|---|
| `hardware/main/rev_b/main_rev_b_routed_clean.kicad_pcb` | `5B934A2E0CC8536975CD0D2DBD70D5A1DBD103390A01564A7CA4600B2EB611A5` | 20 | 129 | Fail |
| `hardware/main/rev_b/main_rev_b_final.kicad_pcb` | `7AF36E85D84DD904510E7BF410F4D256C4FA7AF46B42564C81836A40CA41CF50` | 47 | 7 | Fail |
| `hardware/main/rev_b/reports/main_rev_b_fr241_widthfix.kicad_pcb` (FreeRouting 2.4.1 pass + under-width RF_RESET_N repair) | see `reports/main_rev_b_fr241_widthfix_drc.json` | 19 | 0 (error severity) | Closest candidate |
| `hardware/main/rev_b/reports/main_rev_b_105x75_compact_candidate.kicad_pcb` (103.5 × 70.7 mm compact rework) | see `reports/main_rev_b_105x75_compact_candidate_drc.json` | 31 | 0 | Compact candidate |
| `hardware/esc/rev_b/esc_rev_b.kicad_pcb` | `9BDD634C06EFDA46463C14CCEC4EDEB8DB68155C119F3919E4B8BEA1405B5776` | 499 | 738 | Fail |

All three reports were generated from the listed files with KiCad 9.0.7 on
2026-09-29. Main reports:

- `hardware/main/rev_b/reports/issue13_routed_clean_drc_20260929.json`
- `hardware/main/rev_b/reports/issue13_final_drc_20260929.json`

ESC report:

- `hardware/esc/rev_b/reports/issue13_root_drc_20260929.json`

These counts include unconnected items separately from DRC violations. They
must not be read as fabrication approval. The main-board design-intent audit
also fails unrouted-net, RF-layer/via, and USB/CAN length-skew gates. The ESC
150 mm audit demonstrates placement/footprint membership only; it does not
demonstrate routing or electrical release.

## Manufacturing status

- ERC and schematic connectivity checks are not substitutes for completed PCB
  routing, current DRC, CAM, or physical qualification.
- No current-revision Gerber/drill/centroid/BOM package has passed the guarded
  PCBWay preflight. Existing older Gerbers do not match the present Rev-B
  outlines.
- The ESC stackup is inconsistent across the current PCB and architecture
  documentation (six-layer 4 oz outer / 2 oz inner root PCB versus four-layer
  4 oz outer / 1.5 oz inner documents). Freeze and obtain a fabricator quote
  before release.
- `docs/hardware/PCBWAY_PCBA_RELEASE.md` defines the required inputs, size
  ceilings, low-cost guardrails, and package-generation gate. No outline growth
  is accepted; compaction may be accepted only after all electrical and
  mechanical checks pass again.
- Physical gates in `docs/hardware/VALIDATION_MATRIX.md` remain unrun until
  identified first-article hardware exists.

## Main-board routing attempt — 2026-09-30
- FreeRouting 2.2.4 crashes on the main-board Specctra net (`Cannot invoke
  Object.equals`), so FreeRouting 2.4.1 was used instead.
- A 2.4.1 run on a copy of `main_rev_b_routed_clean.kicad_pcb` completed and,
  after repairing two under-width `/RF_RESET_N` segments, produced
  `reports/main_rev_b_fr241_widthfix.kicad_pcb` with **0 error-severity DRC
  violations and 19 unconnected items** (down from 20). It is preserved as the
  closest candidate; it is still not fabrication-ready.
- The remaining 19 nets (MCU↔RF SPI/control, GNSS_RX, USB pair, 1V1/3V3) sit in
  the dense RP2354B fanout and RF section. A clearance-aware grid A* script was
  trialled but produced clearance/short violations and was discarded; the
  remaining copper requires interactive push-and-shove routing.

## Compact 105 × 75 mm main candidate — 2026-09-30
- `tools/hardware/rework_main_105x75_pwm.py` rebuilt the main board as a
  closed **103.5 × 70.7 mm** envelope (within the user's 105 × 75 mm limit),
  moved the CAN interface block, and installed six adjacent 1×03 PWM headers
  J60–J65 (`+5V / PWM / GND` pin order) driven by RP2354B GPIO34–GPIO39.
- Bulk routing was done with FreeRouting 2.4.1 (node-less net, fanout enabled),
  then the canonical GND planes (F.Cu, B.Cu, In1.Cu) were restored with
  `tools/hardware/add_gnd_zones.py` (solid pad connection) and refilled.
- Result: `hardware/main/rev_b/reports/main_rev_b_105x75_compact_candidate.kicad_pcb`.
  After interactive hand-routing plus a zone refill the board is at
  **6 DRC violations and 8 unconnected items**
  (`main_rev_b_105x75_compact_candidate_drc.json`). The earlier 137-violation
  reading was stale zone fill, not real copper. This is the smallest candidate
  and the best compact-board result; it is **not** fabrication-ready.
- The remaining 8 airwires are U10.10 (/1V1), U10.50 (/3V3), U41.15↔R51.2
  (CC1190_VDD15), U22.6 (3V3_SENS) and four split `/GND` zone islands. The
  remaining 6 violations are local clearances between the 0.8 mm POWER traces /
  vias and neighbouring pads plus one 0.04 mm dangling `/3V3` stub. Scripted
  nudges and both grid routers regress (each added copper collides with
  `/PA_EN`, `/RF_GPIO3`, `/3V3_ADC`, `/RF_GPIO0` on inner layers), so the last
  items require KiCad's interactive push-and-shove router.
- RF impedance: nine off-width `RF_50R` runs (`CC_LNA_P` 0.20 mm,
  `CC_LNA_N` 0.25 mm) were widened to the class spec 0.35 mm
  (`tools/hardware/`). USB differential pair remains in `Default` with no 90 Ω
  rule and ~38 mm DP/DM skew; needs a `USB90` class and skew tuning.
- A follow-up FreeRouting 2.4.1 rip-up/optimizer run on the zone-less cut of the
  same board (fanout + optimizer enabled, 60 passes) reduced the residual from
  36 to 31; 14 under-width (0.187 mm) `/GND` Fanout tracks were widened back to
  the 0.2 mm board minimum. FreeRouting's optimizer then stopped with 0 %
  improvement, so 31 is the tooling plateau.
- Remaining 31 items are RP2354B/QFN fanout and RF nets (3V3 ×7, VDD_CC112 ×4,
  GND ×2, 1V1 ×2, RF_SCLK/nCS, CAN_MISO/nCS, ICM_INT1/nCS,
  RP2354B SWDIO/XIN, SENS_SCLK/MOSI, BARO_SCL, U51_OSC2, CC_LNA_P,
  CC1190_VDD15, GNSS_UART_RX_2V8, 3V3_SENS). FreeRouting's fanout escaped
  496/591 SMD pins and could not fanout the rest; both the single-net and
  multi-layer grid A* finishers (`route_main_net_astar.py`,
  `finish_main_route.py`) report "no path" through the congested fanout because
  the pull-up/power pads have no legal 0.125 mm corridor without rip-up. These
  require interactive push-and-shove routing.

## Seventh PWM actuator channel — 2026-09-30
- Issue #20 requires a seventh independently commanded airframe-effector output.
  The generated main schematic now exposes **PWM_ESC7** on RP2354B GPIO40/ADC0
  (pad 49) with a new 1×03 header **J66** (`+5 V / PWM / GND`), alongside the
  existing J60–J65 (PWM_ESC1–6). `tools/hardware/generate_rev_b_schematics.py`
  is the source of the change and the main hierarchy regenerates with
  **0 ERC violations**; the exported netlist confirms `PWM_ESC7` joins
  `U10.49 (GPIO40/ADC0)` and `J66.2`.
- `mcu_pinmap.json` and `ACTUATOR_IO_720KPH.md` are updated to seven channels.
  Note that RP2350/RP2354B hardware PWM covers GPIO0–GPIO29 only, so the
  actuator outputs are driven by PIO/DMA (GPIO34–GPIO40 are PIO-capable).
- Not yet done for #20: the actuator power path (separate 6.0–8.4 V rail),
  position feedback with stale/jam detection, the J66 footprint on the PCB
  candidate, BOM/connector drawings, and bench validation. The 7th channel is a
  schematic/interconnect change only at this point.

## Next release gates

1. Reconcile each board's exact schematic, PCB, netlist, BOM, stackup, and
   board hash.
2. Complete legal routing without violating current limits, clearances,
   isolation, RF, differential-pair, Kelvin, and thermal constraints.
3. Generate fresh ERC/DRC and design-intent reports from the exact release
   files; resolve all open items and violations.
4. Resolve MPN/sourcing and THT/manual assembly disposition; create and inspect
   the exact PCBWay Gerber, drill, BOM, centroid, IPC-D-356, and assembly-note
   package from those same files.
5. Complete and archive the physical qualification matrix before flight
   release.
