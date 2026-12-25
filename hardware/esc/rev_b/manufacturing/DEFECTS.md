# ESC rev_b 150x150 — verified defects, and the one I got wrong

Measured 2026-12-25 against `esc150_v4.kicad_pcb` with trace-cli 3.3.0 `pcb calc`
(reads the board's real stackup), KiCad 9.0 and KiCad 10.0.8 DRC.

## Copper width requirements, from the real stackup

| current | external 2 oz, 20 C rise | internal 2 oz |
|---|---|---|
| 15 A | **2.07 mm** | 5.4 mm |
| 60 A | **13.98 mm** | 36.4 mm |

The project's own netclasses already encode this: `HIGH_CURRENT` = 1.50 mm,
`BEC_15A` = 2.42 mm, and 54 nets are correctly patterned to `HIGH_CURRENT`
(all six motors' PHASE_A/B/C, BATP, BATN, BATP_IN, SHA/SHB/SHC_I).

## DEFECT: the /5V BEC rail is largely UNROUTED (a subset of the 499)

Follow-up measurement changed the diagnosis. It is not merely under-width:

| point | net | position |
|---|---|---|
| BEC switch-node inductor L701, output pad | `/5V` | (145.7, 128.5) |
| bulk output cap C101, pad 1 | `/5V` | (144.1, 143.9) |

There is **no `/5V` copper at all inside the BEC output area** - zero tracks and
zero vias with a midpoint in x>118, y>108. So the 15 A output of the BEC is not
connected to its own output capacitor. That is one of the 499 unconnected items,
not a width problem.

The width figures below still describe the /5V distribution that does exist, and
they are worth recording because they set the target once routing lands.

This is the finding Darsh's "hand-route the high-current traces" instinct led to.

| measurement | value |
|---|---|
| netclass requirement | 2.42 mm |
| width needed for 15 A | **2.07 mm** |
| actual /5V pours | 6 shapes, **2.8 mm2 each** on In2.Cu |
| narrowest pour row | **0.61 mm -> 3.7 A** |
| median pour row | 1.71 mm -> 8.4 A |
| vias joining /5V layers | **0** |
| /5V tracks | 6 x 0.30 mm on F.Cu, 4 x 0.30 mm on B.Cu |

The six F.Cu tracks are **parallel branch stubs** (~5 mm each, at six different
board locations, zero shared endpoints), not a series trunk. So they do not sum
into one 15 A path - each is a local feed of 3.9 A.

With **zero vias on /5V**, no two layers are electrically joined, so the layers
cannot add. The effective rail capacity is the best single-layer bottleneck:
**3.7 A at the worst point, 8.4 A median. The requirement is 15 A.**

That is a genuine failure of the "15 A at 5 V BEC" requirement, and it is not
fixable by widening one track: it needs a real /5V trunk plus stitching vias.

## CORRECTION: the phase nets are fine, and my alarm was wrong

I initially flagged all 18 phase nets as broken because each has a single
**0.20 mm** track and 60 A needs 14 mm. That was wrong, and I checked before
reporting it as a defect.

Every pad on `/M1_PHASE_A` - all 19 of them, including the 12 mm J1102 lug and
all seven Q1101 FET pads - sits **inside the filled pour on both F.Cu and
In4.Cu**. The 60 A flows through the pour, and the pour was already measured at
43-46 mm of neck with 78-101 A capacity and 44-65 joining vias per net.

So the 0.20 mm track is a **redundant stub inside its own pour**, not the current
path. The phase nets genuinely pass 60 A at 18 um plating (worst 65.1 A, +9 %).

## 50.4 V clearance: 17 real pairs under 0.6 mm

IPC-2221B row **B2 (external, uncoated, <= 3050 m)** requires **0.6 mm** for this
voltage class - not the 0.1 mm I had "corrected" myself to using the internal B4
row. These are external traces, so B2 applies.

After excluding sense, divider and gate nets (a gate is referenced to its own
phase, so only the ~10 V gate-source differential applies), 17 true pairs sit
under 0.6 mm. The worst:

| gap | layer | pair |
|---|---|---|
| 0.300 | B.Cu | M1_BATP <-> BEC HO2 |
| 0.300 | B.Cu | M1_BATP <-> BEC LO2 |
| 0.300 | B.Cu | M2_BATP <-> M2_BUS_CURRENT |
| 0.410 | B.Cu | M2_BATP <-> M2_BUS_DIV_2 |
| 0.500 | B.Cu | M4_BATN <-> M4_NTC |

I fixed one (a dangling GND stub that connected nothing, removed in v4) but the
remaining 17 need re-routing, not a nudge.

## Impedance

0.30 mm on this stackup is **54.75 ohm**, not the 65.5 ohm I estimated. So the
CAN and USB pairs are ~55 ohm single-ended and are **not** impedance-controlled
for a 90 ohm differential pair.

## Router

freerouting 2.4.1 previously stalled for 40-52 min in its fanout stage and never
reached routing. Root cause: `router.fanout.max_passes` was 1 and the board has
2,675 SMD pins needing fanout. Setting it to **0** skips that stage:

```
fanout stage completed ... in 53.23 seconds, escaped pins 710/2886
Auto-routing stage started ... for 1893 unrouted items
```

It now routes. Connectivity at the start of that run was **36.5 %** (1,526 of
2,404 connections unconnected).

## Honest requirement status

| requirement | state |
|---|---|
| <= 150 x 150 mm | **MET** - 150.0000 x 150.0000 |
| **15 A at 5 V BEC** | **FAIL** - rail bottlenecks at 3.7 A, 0 vias joining layers |
| 60 A per motor x 6 | **MET** - 18/18 phases, worst 65.1 A at 18 um, via pour not stub |
| IPC-2221B 0.6 mm | **FAIL** - 17 pairs, worst 0.300 mm |
| routed | **NOT MET** - 36.5 % connectivity |
