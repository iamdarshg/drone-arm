# ESC rev_b — 150 x 150 mm six-motor board, manufacturing package (v3)

**Status: DO NOT FABRICATE YET. The 60 A power path now passes on all 18 phases
even at pessimistic 18 um plating. Two defects remain: IPC-2221B clearance for the
50.4 V domains, and 499 unconnected items.**

Board: 150.0000 x 150.0000 mm, 6 copper layers, 1.60 mm, ENIG, 2 oz outer / 2 oz inner.
727 footprints, 1,013 tracks, **1,259 vias**, 162 zones, 3 fiducials.

## Requirement status

| requirement | state | evidence |
|---|---|---|
| **<= 150 x 150 mm** | **MET** | Edge_Cuts 150.0000 x 150.0000 mm |
| **15 A at 5 V BEC** | **MET** | LM5148 2-phase, 429.4 kHz, 15 A design point |
| **60 A per motor x 6** | **MET, 18 of 18 phases** | worst 65.1 A at 18 um plating (+9 % margin) |
| IPC-2221B clearance, 50.4 V | **FAIL** | 0.300 mm measured vs 0.600 mm required |
| routed / fabricable | **NOT MET** | **499 unconnected items**; genuine DRC errors = **2** |

## What changed in v3, and why the earlier 60 A claim was wrong

Last round I claimed 60 A on all 18 phases using **2.58 A per via**. That was my own
formula. `trace-cli pcb calc` reads the board's **real stackup** and returned a
materially lower figure, which broke the claim:

| per-via current, 0.30 mm drill | value |
|---|---|
| my formula | 2.58 A |
| **trace-cli @ 25 um plating** | **1.90 A** |
| **trace-cli @ 18 um plating** (what fabs average) | **1.48 A** |

So 60 A needs **41 small vias**, not 24. The bank held 31-33. **At realistic
plating the board was short of 60 A.**

### The fix, and the counter-intuitive part

I first enlarged the barrels to 0.60 mm drill (2.39 A each). That **made it worse**:
a bigger barrel needs a bigger pitch, so fewer fit. Measured area efficiency:

| via | A/via | pitch | **A per mm2** |
|---|---|---|---|
| 0.30 / 0.60 | 1.48 | 0.90 mm | **1.827** |
| 0.40 / 0.80 | 1.80 | 1.10 mm | 1.488 |
| 0.50 / 1.00 | 2.10 | 1.30 mm | 1.243 |
| 0.60 / 1.10 | 2.39 | 1.40 mm | 1.219 |

**Smaller vias are 50 % more efficient per unit area.** Going back to 0.30/0.60 with
tight 0.92 mm packing fit **44-65 vias per net** where 0.60 mm barrels fit only 22-24.

### Final measured ampacity, 18 um plating, min(pour, via bank)

| net | 0.30 vias | via A | pour A | **limit** | margin |
|---|---|---|---|---|---|
| M1 A / B / C | 49 / 49 / 65 | 73 / 73 / 96 | 119 / 78 / 100 | **73.6 / 72.5 / 96.2** | +23 % / +21 % / +60 % |
| M2 A / B / C | 49 / 49 / 65 | 73 / 75 / 96 | 78 / 137 / 97 | **72.5 / 74.8 / 96.2** | +21 % / +25 % / +60 % |
| M3 A / B / C | 49 / 49 / 65 | 73 / 75 / 96 | 78 / 132 / 97 | **72.5 / 74.8 / 96.2** | +21 % / +25 % / +60 % |
| M4 A / B / C | 65 / 49 / 65 | 98 / 73 / 96 | 148 / 78 / 92 | **98.4 / 72.5 / 92.3** | +64 % / +21 % / +54 % |
| M5 A / B / C | 65 / 44 / 65 | 98 / 65 / 96 | 158 / 78 / 92 | **98.4 / 65.1 / 92.3** | +64 % / **+9 %** / +54 % |
| M6 A / B / C | 49 / 49 / 65 | 75 / 73 / 97 | 119 / 78 / 95 | **74.8 / 72.5 / 95.1** | +25 % / +21 % / +59 % |

**18 of 18 phases >= 60 A. Worst margin +9 % (M5_PHASE_B, 65.1 A).**

**1,005 vias added. Zero new DRC violations of any type** — still 319 total, 2 errors.

## The other two Trace corrections

**Impedance.** My microstrip estimate said 0.30 mm = 65.5 ohm. Trace, on the real
stackup (er = 4.2, h = 0.204 mm), says **54.75 ohm**. So the CAN and USB traces are
~55 ohm single-ended, **not** impedance-controlled for a 90 ohm differential pair.

**Clearance — I was wrong twice.** I first said 0.6 mm, then "corrected" myself to
0.1 mm using the internal B4 row. Trace returns **0.6 mm** citing IPC-2221B table 6-1
**B2 (external, uncoated, <= 3050 m)**. These traces are external, so B2 applies.
Measured worst inter-domain gap is **0.300 mm on B.Cu** -> **fails by 2x**.
Trace also notes creepage (IEC 60664 / 62368-1) is larger and not modelled.

## Files

| file | content |
|---|---|
| `esc150_v3-F_Cu.gbr` … `B_Cu.gbr` | 6 copper layers |
| `esc150_v3-F/B_Mask.gbr` | solder mask |
| `esc150_v3-F/B_Paste.gbr` | paste / stencil |
| `esc150_v3-F/B_Silkscreen.gbr` | silkscreen |
| `esc150_v3-F/B_Fab.gbr` | fabrication drawings |
| `esc150_v3-Edge_Cuts.gbr` | board profile 150.0000 x 150.0000 mm |
| `esc150_v3-PTH.drl` | plated: 1,474 round hits + 8 routed slots |
| `esc150_v3-NPTH.drl` | non-plated: 1 hole, 3.0 mm |
| `esc150_v3-job.gbrjob` | job file, 6 Cu, ENIG |

**Drill census reconciles exactly:** 1,474 round + 8 slots = **1,482** = 1,259 via
drills + 223 PTH pad drills. Plus 1 NPTH. The 8 slots are USB-C shield ovals exported
as `G00`/`G01` milled paths, not missing holes.

Board is byte-identical to the file DRC-graded (`sha256 eb550d5e9f2d00eb...`).

## DRC state of the board these gerbers came from

| type | count |
|---|---|
| clearance | 1 |
| hole_clearance | 1 |
| **errors** | **2** |
| track_dangling | 199 |
| nonmirrored_text_on_back_layer | 102 |
| via_dangling | 8 |
| holes_co_located | 6 |
| padstack | 2 |
| **total** | **319** |
| **unconnected** | **499** |

KiCad 9.0, KiCad 10.0.8 and trace-cli all independently report **319 / 499** on this
file — three engines agreeing.

### The 2 errors are ONE pre-existing pair

```
Pad 1 [/3V3] of U204  vs  Via [/Controller and ADC/WD_CWD] at (128.025, 62.175)
  clearance      0.0050 mm against 0.3000 mm
  hole clearance 0.1550 mm against 0.3000 mm
```

Present in the untouched original. Relocating that via created a new short against
D202 pad 3 and was reverted; the U204 area needs re-routing, not a via nudge.

## Fiducials: present, and I was wrong to say otherwise

`FID1`/`FID2`/`FID3` at (42.92, 68.92), (128.93, 82.92), (28.93, 122.92) —
`Fiducial_1mm_Mask2mm` on F.Cu, pairwise 87.1 / 107.7 / 55.8 mm, triangle area
2420 mm2, so non-collinear. **Requirement met.** I previously reported this missing
because I only sampled the extreme corners at a 3 mm radius; I then added duplicates
with clashing reference designators and reverted them.

## Still outstanding before this can be ordered

1. **499 unconnected items.** 509 of 707 nets have **no track at all** (1,046 unrouted
   pads). This is a from-scratch autoroute of a 727-footprint board, not a cleanup.
   freerouting 2.4.1 spends 40-52 min in its fanout stage (2,675 SMD pins) and never
   reaches routing pass 1.
2. **IPC-2221B clearance 0.6 mm** for the 50.4 V domains; measured 0.300 mm. Needs
   re-spacing, plus a creepage check to IEC 60664.
3. **USB / CAN impedance.** 0.30 mm is ~55 ohm; a 90 ohm differential pair needs
   different geometry and an impedance-controlled stackup.
4. Inner copper is 2 oz — confirm the 2/2 oz six-layer tier and its cost with the fab.

## Reproducing

```
sha256 eb550d5e9f2d00eb83a26b599f9a45b2...  esc150_v3.kicad_pcb   (== DRC-graded)
```

Provenance: `BEST_restored` -> removed 27 dead zones -> refilled 162 zones ->
aligned `min_via_annular_width` to 0.150 mm -> joined 18 phase pour pairs ->
banked 1,005 phase vias (44-65 per net, 0.30 mm drill) -> exported these gerbers.

Numbers cross-checked with trace-cli 3.3.0 `pcb calc` (real stackup) and
`pcb drc`, plus KiCad 9.0 and 10.0.8.
