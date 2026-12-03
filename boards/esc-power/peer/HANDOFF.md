# esc-power — handoff for a peer agent

Everything here is a measurement with its script named, or it is marked as an assumption.
Read this before touching the board; most of the obvious moves are already measured dead and
repeating them costs a couple of hours.

Board of record: `revc8_r6_4mil.kicad_pcb` + `revc8_r6_4mil.kicad_pro` (3,541,960 B,
SHA-256 `E0480FA4E87296E64A5AFB6FE39090BEE36C7D43732AEDAE798E5EBE82C598D5`).
Rules: 4 copper layers, 1.6 mm, ENIG, **0.203 mm minimum trace**, **0.200 mm clearance**,
via **0.600/0.300**, `min_through_hole` 0.300, hole-to-hole 0.250.

**Current gate: 47 unconnected / 0 violations / 0 shorts / 0 crossings / 0 hand wires /
295 vias all through / min drill 0.300.** Get this number yourself before changing anything
(commands in `peer/README.md`); if you measure a different baseline, stop and tell me, because
that means we are looking at different files.

## Where the 47 opens come from

Classified from the DRC and from the islands either side of each row:

| class | count | what it is |
|---|---|---|
| zone↔zone | 0 | none on this board (unlike esc-console's 17) |
| zone↔pad / zone↔track | **16** | U11–U16 phase and nFAULT/DRV_ENABLE pads sitting **9.5–60 mm outside** their own pour outline |
| pad↔pad, pad↔track, track↔track | 31 | driver escape field (0.500 mm pitch rows) and the M5/M4 trunks |

Per-net head from the DRC: `M1_VIN`, `M6_VIN` and the DGND/AGND/phase family dominate; the
rest are single rows.

## Already measured dead — do not repeat

| method | result |
|---|---|
| full refill of all 39 zones | 47 → 47 |
| phase-zone local clearance 0.150 / 0.100 / 0.080 | 47 → 47 each |
| growing all 18 phase zones with a +1.2 mm rect around each out-of-outline pad | 47 → 47 |
| `ZONE_CONNECTION_FULL` / `THT_THERMAL` on the GND pours | 47 → 47 / worse |
| straight bridges over 40 DRC rows (`bridge_rows.py`, 0.150 mm track, pre-DRC foreign check) | 0 accepted: 20 rows `too wide` (16–125 mm), near ones blocked at −0.093 / 0.106 / −0.102 / 0.009 mm |
| island-join A* per net (`route_isl.py`, board rules) | `M1_VIN` 1.508 mm and `M6_VIN` 1.527 mm closed (51 → 50 → 49); `M5_VIN`/`M4_VIN`/`nFAULT_ALL`/`DRV_ENABLE` all `no path`; `DGND` 0.840 mm closed nothing and added 2 warnings |
| freerouting full pass (`revc8_m6.ses` → `esp_m6.kicad_pcb`) | 158 opens after import (exactly the merged baseline) **with 22–24 shorts** → rejected |
| freerouting fanout-only | added 509 dangling items and 359 connecting-nothing vias; 158 → 176 opens, +26 shorts |
| copperline initial closing passes | see esc-console's `RESULT.md` for the method; on this board nothing was promoted either |

## What is actually left

1. **The 16 pad↔zone rows are missing copper, not zone geometry.** Each needs a real route
   from the zone body to the pad, sized for the current class — that is 10–60 mm per row.
   The pads are outside their pour, so no zone edit can absorb them (`contain.py`: for every
   U11–U16 phase pad `inOutline False inFill False`).
2. **The driver escape field** (U11–U16, 0.500 mm pitch, 0.300 mm pads) is where the pad↔pad
   and pad↔track rows live. A 0.203 mm track needs 0.203 mm each side; the pad gap is
   0.200 mm, so no through via fits between pads and the route must leave axially.
3. **Thermal reality check before you spend effort on the phase nets**: the low-side FET is
   at T_j 162.4 °C worst node at 50 A with **+12.6 K** margin against 175 °C, using the
   digitised Infineon IPTC014N10NM5 curve (k150 = 1.788 ± 0.006). Every phase pour you add
   improves that margin. Do not trade away phase copper for signal routing without telling me.

## Two known defects that are not yours to fix

- `C1`–`C6` are **empty footprints with one 8 × 8 mm pad each and no net clause** — a
  placeholder DC-link row at y = 116.5, x = 6.0 / 28.3 / 50.6 / 72.9 / 95.2 / 117.5. Real
  bulk capacitance today is 72.6 µF on `BATN`. Sizing says the bank needs **≥14 caps at
  1.85 A ripple** (the binding limit is ripple current, 22.5–27.5 A rms at 50 A, not
  capacitance). The row cannot take a part until it is rebuilt as real two-lead footprints.
- `J1`–`J6`, `P1`–`P18`, `RS1`, `RS2`, `U20`–`U37`, `U40` are netless (564 pads) — inherited
  from the record board, needs the schematic.

## Constraints

- Never modify files outside `boards/esc-power/` on this branch, and never on `main`.
- No fab order, no cart, no login.
- One heavy job at a time; this host is shared. Print free RAM before and after a long run.
- Anything you cannot close: name the obstacle with coordinates. A measured "cannot" is a
  real result; a claimed "closed" that does not survive my re-run is not.