# ADVICE_PARTIAL — esc-console `r49_4mil.kicad_pcb` (68 opens / 0 DRC violations)

Status: **partial, unverified where marked**. Written at the lead's request (stop order, 2026-12-03 ~03:00) after the session turned out to be routed to deepseek-v4.1-flash-1017 rather than gpt-6.2-astra. Everything below was measured on this machine; the two failures of my own tooling are recorded so the new advisor does not inherit them.

Method note: every DRC figure is `kicad-cli pcb drc --format json --severity-all` on a copy of the shipped pair (`work\r49_4mil.kicad_pcb` + `.kicad_pro`, SHA-256 of the board identical to the shipped file). Baseline reproduced exactly: **0 violations, 68 unconnected items** (`work\drc_base.json`).

---

## 1. Where the 68 rows are (measured)

Rows per net (48 nets carry exactly one row, four nets carry more):

| net | rows | | net | rows |
|---|---|---|---|---|
| +3V3_REF_A | 9 | | DGND | 5 |
| AGND | 6 | | +1V1 | 4 |
| PWM_M4_C, ADC_RESET | 1 each | | 19× ANAMID_*, 3× ANA_* | 1 each |
| SWCLK, PWM_M3_A/M4_B/M5_A/M6_B, NTC_M1/M2/M4/M6, BUS_I_A/B, CSA_M4_A/C, CSA_M5_B, CSA_M6_A/C, CSA_M7_A, QSPI_IO0, ADC_DOUTA, ADC_DOUTB | 1 each | | | |

Row kinds (from the JSON `items` of each row):

* **Signal rows, 51 of 68**, all of the shape "field side has zero copper, the far side is a lone pad or a lone chain": 18 PTH↔Pad (J_H1/J_H2/J_H3 headers ↔ U1/R/C), 17 Pad↔Track (mostly `ANAMID_*`: the R-divider island ↔ the `C2xx` cap; plus U1.9↔PWM_M4_C chain, U1.47↔ADC_RESET chain, U8.10/U17.6↔+3V3 tracks), 11 Pad↔Pad (+1V1 4 rows on U1 alone, QSPI_IO0, ADC_DOUTA, ADC_DOUTB), 4 further Pad↔Track, 1 Track↔Track (AGND F.Cu vs B.Cu stubs in the analog block).
* **Plane rows, 17 of 68**: every one is a **zone listed against itself** ("Zone [DGND] on F.Cu, priority 1" ↔ the same description, the same `pos` = zone bbox corner 44.6,14.5 — `drc_base.json`): DGND F.Cu ×5, +3V3_REF_A F.Cu ×6, AGND F.Cu ×5. These are single intact pours that are electrically split into separate filled islands. The island map counts: DGND 6 islands, +3V3_REF_A 12, AGND 3.
* **Zero rows are the "131 netless pads" artefact** — every row's items carry real nets (the 131 netless pads exist, 861 pads in total, 730 netted; checked by text parse of the board).

Copper looks like: 3,334 segments, 0 arcs, 340 vias (every one a through via, 0.600/0.300), 7 zone definitions producing 48 filled polygons (AGND F.Cu 14, DGND F.Cu 11, +3V3_REF_A F.Cu 10, DGND B.Cu 3, AGND B.Cu 2, AGND/In1.Cu 3, +3V3_REF_A/In2.Cu 5).

I have **not** published the detailed gap table yet (pad → island → nearest same-net island and its distance). `work\isl.json` + `work\probe.py` generate it; `work\basin.py` already gives the shape of it for these examples: SWCLK U1.33↔J_H1.18 = 55.1 mm, ADC_DOUTA U1.52↔U14.24 = 28.4 mm, QSPI_IO0 U1.72↔U4.5 = 12.5 mm, PWM_M3_A U1.3↔J_H2.9 = 68.7 mm, +1V1 U1 pins 63↔65 = 0.60 mm, 65↔51 4.5 mm, 32↔10 6.9 mm, 32↔51 6.0 mm. So most signal opens are tens of millimetres of unwired route, and the field-side row (the divider output to its cap / to the header) is the last inch.

---

## 2. Reachability, in the two states I could test (measured / partly unverified)

**(a) Closable by copper alone, single failure allowed (shipped state).** I built the "is there an F.Cu strip corridor out of this pad that reaches a legal via ring" test from a 0.05 mm raster of the shipped state with the DRC clearance (other-net copper ≥ 0.275 mm for a 0.150 mm strip, ≥ 0.375 mm for a 0.600/0.300 via) and three versions of the seed rule. **My first two versions had a seed bug** (they seeded inside the pad square, which is clear of other-net copper by definition, and reported a false 2.1 mm "escape" out of a pad walled at 0.325 mm; a second version seeded only from the pad *edge* and reported NONE for every field pad; the third is `work\esc3.py`). With the corrected seed (`work\esc3.py`, output `work\esc3.json`):

* 52 of the 70 queried pad ends report **NONE** on all four layers (`esc3.json`: 21 of 21 field pads + 31 of 49 in the other group) — no strip corridor with ≥ 0.375 mm clearance anywhere in a 0.9 mm box around the pad. The 18 that do report a corridor are exactly the J_H1/J_H2/J_H3 header ends. (An earlier draft of this file said "41 of 48 net-ends"; that was a miscount — the data files are authoritative.) The blocking item is always **an inner-layer track passing directly under the pad row** (e.g. NTC_M1's R124A.1 sits on `In2` track CSA_M6_B at −0.078 mm, NTC_M2's R125A.1 on the same track at −0.078 and on B.Cu ANA_BUS_I_B at −0.010, CSA_M4_A on B.Cu ANA_CSA_M6_A at −0.070), and the rows of field parts are 0.30 mm apart in y, so the top side has no corridor either (the ANAMID trace of the row above runs 0.30 mm below the next row).
* The J_H1/J_H2/J_H3 PTH ends report a 1.03–1.05 mm escape on every layer (open field next to the headers) — the header side is routable; the U1/U15/U16 side is not.
* These are **straight-cell connectivities**, not a router. Treat "NONE" as "not by a straight 0.15 mm strip out of the pad", not as proof that no dogleg exists.

**(b) If one violation per row is permitted (via-in-pad / via 0.054 mm from the pad centre).** That is the only move that produces a lane: the rules allow a via centred within 0.054 mm of the pad centre to hold 0.300 mm hole-to-pad and 0.200 mm to other-net metal; its annulus then needs 0.400 mm to the neighbouring pad and to other-net copper on all layers. 33 of the 68 rows (the `ANAMID_*` 19, `ANA_*` 3, and the 11 connector-side rows) have their *other* end already free of that geometry, so they would close with a second via-in-pad plus a 0.15 mm jog inside the field. The U1 rows (SWCLK, the five PWM nets, QSPI_IO0, ADC_DOUTA/B, ADC_RESET, +1V1) cannot: U1's own landing pitch is 0.40 mm and the inner layers run clear under its edge pads (XOUT_12M In1 track at −0.035 mm from SWCLK U1.33). **This is derived from the models above, not from a DRC run — unverified.**

**(c) The 17 plane rows cannot be closed by moving vias or pads.** All same-net pour-to-pour gaps I measured are **≥ 0.31 mm** (min 0.313 mm +3V3 on F.Cu at 77.77,22.59; 0.321 mm AGND B.Cu at 90.46,59.18; 0.360 mm AGND In1; 0.551 mm the known DGND filler), i.e. legal for a 0.300 mm-wide bridge (needs 0.200 each side) in the shipped clearance — but a wider strip (0.40 mm) needs a 0.040 mm mouth move, and a 0.60 mm strip needs 0.140 mm, which no via or pad move can produce inside a pour mouth. So the plane rows are closable "cheaply" only because the rules are loose, not because the layout allows it.

**Cannot-close list in state (a):** every signal row whose only legal far end is a U1/U15/U16 land (the U1 rows above, the 3 `ANA_*` ADC rows, `ADC_RESET`, `ADC_DOUTA`, `ADC_DOUTB`, `QSPI_IO0`, `+1V1`) — 15 rows — plus **all 17 plane rows in their exact form** (they need a bridge or a zone-flattening change, not a move). The other 36 rows sit in the ambiguity band: a node can reach them, but possibly only with one clearance row left over.

**Effective DGND pour shape (measured).** The F.Cu DGND zone's outline is the 106 × 59 mm board rectangle, but its effective fill is far smaller: `TransformShapeToPolygon` returns 11 outlines (largest 12,719 points, area start at 58.91,27.90) — i.e. the zone value is a set of raster regions, and the parts of the rectangle it does not cover are non-value. That is why so many DGND pins read as unconnected: the plane does not reach them.

**What I did NOT finish (unverified):** the single-DGND-zone / single-outline refill experiment. `work\t5.kicad_pcb` replaces that zone's stored fill with the exact effective-outline polygon above (keepout forbidding tracks/vias/pads/pours). Its first kicad-cli run **failed to load** the file (bad `filled_polygon` grammar), but the corrected file then ran: **0 violations, 68 unconnected items** — i.e. flattening the DGND zone to one effective polygon did not change the 68 (this is a measured result; it says the DGND *rows* are not caused by the zone being stored as several islands). My earlier attempts at "convert the zone to a non-pour" (`work\t1`, `work\t2`, plus pcbnew API conversion and the API-saved text `footprints not_allowed`) all produced **199 `items_not_allowed` violations and the same 68 opens** — because with those variants KiCad still kept the old filled polygons (an API re-save with `SetIsRuleArea` preserved `(filled_polygon …)` blocks, and the keepout accepted BAT_P_1 tracks that the real outline excludes). Do not quote 199 as a board number.

---

## 3. KiCad 9 traps and my own tooling failures (measured)

1. **Zone = one object over many filled islands.** A `(zone)` is a single item; its `(filled_polygon ...)` children are separate islands and KiCad reports "missing connection" rows between islands of the same zone, with both `items[].description` identical and `pos` = the zone's bbox corner. Any script that assumes one polygon per zone will under-count plane opens.
2. **Editing a zone's polygon from the text parser is not enough**: the stored fill is authoritative for DRC, and removing/normalising the zone can leave stale fills. Zone geometry must be read with `TransformShapeToPolygon` (returns a `SHAPE_POLY_SET`; points via `COutline(i).CPoint(j)`, `SHAPE_LINE_CHAIN` is **not** iterable). `GetFilledPolysList` / `GetKeepoutOutlines` gave nothing usable headless.
3. **A filled_polygon must be written as `(filled_polygon (layer "F.Cu") (pts …))`** — pcbnew emits `(arc_segments …)` in that slot in some states and kicad-cli then rejects the file outright ("Failed to load board"). Re-saved boards can also normalise `(xy 44.6 14.5)` to `(xy 44.600000 14.500000)`; the "conversion" of the DGND zone was in fact not applied (the file still had the polygon in original order, only numbers rewritten), so a text-based edit of a *saved* file is the reliable path, not "pcbnew API then re-save".
4. **Parser traps that produced false zeros for me**: KiCad writes `((polygon` with two opening parens, so a tokeniser that glues the head must normalise `(\s*` → `( `; `(pts (xy …))` puts the point list at `pts[0]` not `pts[1]`; top-level `(net 0 "")` must unpack as three fields; PowerShell `-replace` with nested quotes fails (use the file-editor tools).
5. **dcr rows carry net names, so the "68 are netless-pad artefacts" hypothesis is false for this board** — worth stating explicitly in the final advice.
6. Coincident rows can hide one defect: `GetUnconnectedCount`/DRC counts each needed connection once; a single missing trace between two lone pads is exactly 1 row, so 68 rows ≈ 68 pieces of missing copper, not 68 independent defects.
7. Two of my own measurement scripts (`esc.py`, `esc2.py`) contained the seed-inside-the-pad bug and produced a false "escape possible from every pad" table; `esc3.py` is the fixed one, `esc4.py` (via-in-pad permitted model) was running when the lead stopped me and has **no output**.
8. A first attempt at a DRC-backed experiment wrote a keepout by text and got "Found 199 violations, Found 68 unconnected items" — that number is an artefact of a keepout that still carried a stale fill, not a board property.

Files left in `work\` (kept as instructed): `kparse.py` (S-expression parser), `islands.py` (union-find island loader), `isl.json` (island map), `near.txt`, `diag.txt` / `diag_field.txt` / `diag_conn.txt` (per-pad clearance distances), `raster.npz` (0.05 mm copper raster, 4 layers), `esc3.json` (per-pad corridor test), `probe.py` / `basin.py` (gap tables), `drc_base.json`, `t1…t5.*` (keepout experiments), `esc4.py` (unfinished model).

Host state after stopping: 2,473 MB free of 23,764 MB; no heavy job of mine is running.