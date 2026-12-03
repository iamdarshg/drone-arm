## 1. Mechanism, with counts

**68 missing connections, zero violations. There are 35 pad–pad rows, not 51, and none of the 17 connector pad pairs requires a new via merely because of the pad layers.** I counted the 68 `unconnected_items` records and classified their 136 endpoint descriptions in `D:\ep-audit-evidence\route2\advisor\work\grade_base\drc.json` (KiCad 9.0.7, 2026-12-02 23:35:08; `base.kicad_pcb` and `base.kicad_pro` alongside it). Its `violations` array is empty. This is a reading of the existing paired-project run, not a fresh run or a byte-for-byte verification of its inputs; see §4. I checked representative pad, track and zone UUIDs against the specified production board.

| Endpoints in that JSON | Rows | Physical interpretation |
|---|---:|---|
| Two pads, both labelled F.Cu | 18 | Two surface pads; may or may not have a clear top-layer path. |
| Two pads, F.Cu and PTH without a layer suffix | 17 | The text classifier calls these “cross-layer.” The connector barrel is already plated through; F.Cu is common to both ends. For example, J_H1.18 has `layers "*.Cu"`, `remove_unused_layers no`. |
| Zone–zone | 16 | Both items name the same F.Cu zone definition; the definition contains multiple pieces of filled copper. |
| Pad–track, same layer | 14 | A pad component must reach an existing copper component, not necessarily the reported end of that track. |
| Pad–track, different layers | 2 | PWM_M4_C (F.Cu/In2.Cu) and ANAMID_CSA_M7_B (F.Cu/In1.Cu). |
| Track–track, different layers | 1 | AGND (F.Cu/B.Cu). |

**51** is the number of rows with *at least one pad* (35 + 16); **17** rows involve a track (16 + 1). By net: +3V3_REF_A 9, AGND 6, DGND 5, +1V1 4, and 44 other nets with one each. The board inventory in `work\inv.txt` identifies **23** two-pad nets among these open nets with no segments, vias or zones: 17 connector nets and six surface-pad nets. PWM_M4_C is not one of them: it already has 22 segments and two vias. +1V1 is a separate case: five pads, no routed copper, four missing joins. A two-pad net needs one *electrical path*, not necessarily one straight segment.

**Pad–pad distance.** I used the Euclidean distance between the two reported pad centres in board mm, not edge clearance or routed length. These bins apply to this specific JSON:

| Centre distance | F.Cu–F.Cu | F.Cu–PTH | Total | Which rows |
|---|---:|---:|---:|---|
| ≤3 mm | 1 | 0 | **1** | +1V1 U1.63–65, 0.800 mm; a different supply pin is between them. |
| >3 to 20 mm | 11 | 0 | **11** | The other three +1V1 rows; QSPI_IO0; ANAMID_NTC_M5, ANAMID_CSA_M7_C, ANAMID_NTC_M1, ANAMID_CSA_M3_C, ANAMID_CSA_M6_B, ANAMID_BUS_I_B and ANAMID_CSA_M5_B. |
| >20 mm | 6 | 17 | **23** | ANA_BUS_V, ANA_CSA_M6_B, ANA_CSA_M7_C, ANA_CSA_M4_B, ADC_DOUTA/B; all 17 connector rows. |

**The zone rows report one object twice, but that does not make the missing connection fictitious.** Matching the endpoint UUIDs to the production board gives the following. The repeated position is the parent outline anchor, not a stitch location. In particular, `(44.6,14.5)` is literally the first vertex of the DGND outline, before any of its filled polygons.

| F.Cu zone | Parent UUID | Report position (mm) | Zone–zone rows | `filled_polygon` records under that parent |
|---|---|---|---:|---:|
| DGND | `3e143cfa-ff83-49af-a641-52a3e200a2e2` | 44.6, 14.5 | 5 | 11 |
| +3V3_REF_A | `c5407f5e-060e-4713-94c8-2fc2515a245a` | 72.0, 14.6 | 6 | 10 |
| AGND | `26688196-7970-491c-b674-4df5e6ed0ac7` | 100.5, 14.6 | 5 | 14 |

The board thus has separate pieces of pour under each of these three UUIDs. KiCad reports the parent for each side of a missing join between components containing fill; it does **not** give the two subpolygon indices. Some pieces can be connected elsewhere by pads, tracks or vias, so neither “one open per polygon” nor “16 harmless filler artifacts” follows. I could not uniquely assign each of the 16 rows to two polygon indices or prove which islands serve pins. The B.Cu DGND pocket is not the reported object in any of the 16.

## 2. Ceiling

**Best evidenced clean count in this diagnosis: 68. Minimum after copper edits: unknown.** Zero is the mathematical lower bound, not a demonstrated route on this placement. No row is proved unclosable if foreign routes and via sites can move. Equally, no clean edited board in this pass establishes a count below 68. Do not subtract the 16 zone rows or the 23 bare nets to manufacture a new score.

Two obstacles can be located without any routing model. At U1, +1V1 pads 63 `(81.275,15.725)` and 65 `(80.475,15.725)` straddle **+3V3_REF_A pad 64** at `(80.875,15.725)`. The obvious 0.800-mm straight trace is a short. Likewise, the direct +3V3_REF_A chord across U8 from pad 10 `(54.125,56.725)` to pad 1 `(51.325,56.725)` crosses **DGND exposed pad 11**, centred at `(52.725,57.725)` with a 1.65 × 2.4 mm anchor and additional copper primitives. Neither fixed land should be moved independently of its footprint. Route around them. Near SWCLK, the F.Cu **SWDIO** escape `3178dbcf-f99c-4d23-b5e1-25a58dc76365` runs from `(79.675,24.7657)` to `(79.675,25.625)`, next to U1.33 at `(79.275,25.625)`. Shove its free routing, not its pad, if a common escape channel needs widening. These are obstacles to particular paths, not impossibility proofs. No specific component relocation has been shown necessary.

## 3. An ordered plan

All coordinates are absolute board mm. These are **candidate edits, not DRC-passed routes**. Use the existing 0.200-mm nominal track and 0.600/0.300-mm through via as starting geometries, not the 0.100-mm drill for a through hole. Keep an edit only after refill, a lower target-net open count, no opens transferred to other nets and zero violations in the paired project. Compare per-net counts, not row numbers. Order below favours local edits before shared escape-field rework.

1. **+3V3_REF_A, U8.10 to U8.1, F.Cu; local shove, no part move.** U8.1 already touches track `055b1fdd-68d6-494d-a061-42deaf695118` at `(51.325,56.725)`. First test a U-shaped connection around the low-y end of pad 11: `(54.125,56.725) → (54.125,55.975) → (53.825,55.675) → (51.625,55.675) → (51.325,55.975) → (51.325,56.725)`. This is **not an add-only path**. The transverse leg clears pad 11's y=56.025 tip, but NRST track `339795a2-24f2-4626-9ed2-cb60663505b4` lies at y=55.6982, and `ad9fca3c-fe4c-40c4-847e-0e1d2c67282c` turns diagonally toward the proposed right leg. At 0.200-mm widths and 0.200-mm clearance these centre lines need 0.400 mm separation. Locally shove the NRST horizontal run toward lower y (at most 55.275 alongside the new transverse leg), carry its diagonal bend clear of the right leg, and reconnect NRST without breaking its branches. If this cannot be done cheaply, defer U8 and start with the U1 dogleg below. No moved-NRST corridor has been verified.
2. **+1V1, one local tree with four possible joins, no part move.** On F.Cu first try U1.63 → `(81.275,15.075)` → `(81.175,14.975)` → `(80.575,14.975)` → `(80.475,15.075)` → U1.65. This goes around the toe of U1.64 rather than across it. For the remaining branches, escape U1.10 `(73.325,20.475)` to the left, U1.32 `(78.875,25.625)` toward increasing y and U1.51 `(83.225,20.475)` to the right. Join to the 63/65 branch with a common B.Cu trunk and F.Cu dogbones to staggered through vias **outside** the pin rows. Reserve these sites jointly with the adjacent PWM and ADC escapes. No clearance-proved via centres or power-width qualification yet; this is a supply, not a justification to use the smallest drawable width.
3. **AGND, join existing F.Cu and B.Cu clusters before adding isolated stitches.** Start from F.Cu `50668da8-0fb9-4e0b-a86f-f2346eff0e55`, ending at `(86.3525,64.303)`. Test a through via at the B.Cu segment start `(84.7632,65.5784)`, UUID `8745b3c2-db69-4f21-a4a0-b7e6b88fb7ff`; candidate F.Cu approach from the first endpoint via `(86.0386,64.303)` then diagonally to the via. If that site is occupied on any layer, slide along the B.Cu segment toward `(84.7632,70.7932)` and reroute the top approach. Check whether the barrel also intersects the **connected** In1.Cu AGND fill. One barrel may join three components, but a landing in the wrong In1 island buys nothing. No part move specified.
4. **ADC filter branches, F.Cu, one net at a time.** Keep the existing resistor-to-resistor copper. Tee each capacitor pad 1 into its own junction, not into the nearby ground pad or an adjacent channel. For ANAMID_CSA_M7_C test C220.1 `(77.645,62.855)` → `(77.645,58.785)` → R120B.1 `(77.715,58.715)`; for