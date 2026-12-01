# esc-power route integration - NOT ACCEPTED

- measured: 2026-11-28 05:21:08
- reason: acceptance gate failed: shorts=22, crossings=0, opens=158 (need shorts==0, crossings==0, opens<158); the import is **not deterministic**: across 3 identical runs of the same SES, shorts ranged 22-24 while opens stayed 158; the shorts count is a sample, not a constant
- ses: `revc8_m6.ses` (419500 bytes)

## What was graded, and against what

The board of record is `esc-power/revc8_v11_fab.kicad_pcb`: **64 opens** on
the 94 `*_JB` jumper nets (their names are suffixed, e.g. `M1_GAH_JB`),
48 `lib_footprint_mismatch` violations, 0 shorts,
0 crossings. It is unchanged by this run (sha256 still
`6450619B...1FB422A0`).

The router cannot route a net that exists only on one pad, so the candidate
board is `route/esp_merged.kicad_pcb`: the same board with those 94 `_JB`
nets re-pointed at their parents. That re-pointing is what turns 64 opens
into **158 opens**, and **158 is the baseline this SES had to beat**.
Every number below is from the merged lineage, not the board of record.

`revc8_m6.ses` (419500 bytes) imported onto that board and produced a real
board, so the numbers are measured on it.

| metric | value | gate |
| --- | --- | --- |
| opens | **158** | must be < 158 |
| violations | 190 | - |
| net violations | 142 | - |
| shorts | **22** | must be 0 |
| crossings | **0** | must be 0 |
| tracks on board | 3039 | baseline 1774 |
| vias on board | 344 | baseline 280 |

Gate: acceptance gate failed: shorts=22, crossings=0, opens=158 (need shorts==0, crossings==0, opens<158); the import is **not deterministic**: across 3 identical runs of the same SES, shorts ranged 22-24 while opens stayed 158; the shorts count is a sample, not a constant

Type histogram: `{"clearance": 14, "copper_edge_clearance": 4, "lib_footprint_mismatch": 48, "shorting_items": 22, "solder_mask_bridge": 42, "track_dangling": 14, "via_dangling": 46}`

Opens by net: `{"+3V3_REF_A": 1, "BATN_K": 2, "DGND": 7, "DRV_ENABLE": 3, "M1_GAH": 1, "M1_GAL": 1, "M1_GCH": 1, "M1_PHA": 1, "M1_PHB": 1, "M1_PHC": 1, "M1_SNA_K": 1, "M1_SNB_K": 1, "M1_SNC_K": 1, "M1_VIN": 2, "M2_GAH": 1, "M2_GAL": 1, "M2_GBH": 1, "M2_PHA": 1, "M2_PHB": 1, "M2_PHC": 1, "M2_SNA_K": 1, "M2_SNB_K": 1, "M2_SNC_K": 1, "M3_GAH": 2, "M3_GAL": 2, "M3_GBH": 2, "M3_GBL": 2, "M3_GCH": 1, "M3_GCL": 1, "M3_PHA": 1, "M3_PHB": 1, "M3_PHC": 3, "M3_SNA_K": 1, "M3_SNB_K": 1, "M3_SNC_K": 1, "M4_GAH": 1, "M4_GAL": 1, "M4_GCH": 1, "M4_GCL": 1, "M4_PHA": 1, "M4_PHB": 1, "M4_PHC": 1, "M4_SNA_K": 1, "M4_SNB_K": 1, "M4_SNC_K": 1, "M4_VIN": 2, "M5_GAH": 1, "M5_GAL": 1, "M5_GBH": 1, "M5_GBL": 1, "M5_GCH": 1, "M5_GCL": 1, "M5_PHA": 1, "M5_PHB": 1, "M5_PHC": 1, "M5_SNA_K": 1, "M5_SNB_K": 1, "M5_SNC_K": 1, "M5_VIN": 3, "M6_GAH": 2, "M6_GAL": 2, "M6_GBH": 2, "M6_GBL": 2, "M6_GCH": 1, "M6_GCL": 1, "M6_PHA": 1, "M6_PHB": 2, "M6_PHC": 1, "M6_SNA_K": 1, "M6_SNB_K": 1, "M6_SNC_K": 1, "M6_VIN": 5, "SPI_MISO": 6, "SPI_MOSI": 6, "SPI_SCLK": 3, "nCS_M1": 1, "nCS_M2": 1, "nCS_M3": 1, "nCS_M5": 1, "nFAULT_ALL": 4}`

apply_ses.py reports its own count as tracks+vias: **2054 before** (1774 tracks + 280 vias)
-> **3383 after** (3039 tracks + 344 vias), delta **+1329 reconciled as
+1265 tracks and +64 vias**. Our probes count the two classes separately,
so the "+1329" in the apply log must not be compared directly against 1774.

Result: opens stayed at the **158** baseline (needed < 158) and the import
introduced shorts (needed 0), so it is rejected.

## Run-to-run spread

The import is **not deterministic**: across 3 identical runs of the same SES, shorts ranged 22-24 while opens stayed 158; the shorts count is a sample, not a constant

## apply_ses.py output

```
placement section removed: True -> D:\ep-audit-evidence\fab-ready\route\esp_m6.kicad_pcb.noplacement.ses
import ok=True tracks 2054 -> 3383 (delta +1329)
opens immediately after import (pre-refill): 158
refilled; zone filled polygons 69
vias 344 ; UNCONN 158
saved D:\ep-audit-evidence\fab-ready\route\esp_m6.kicad_pcb 3667119 bytes
APPLIED {"board": "esp_m6.kicad_pcb", "delta": 1329, "filled_polys": 69, "import_ok": true, "opens": 158, "opens_pre_refill": 158, "out_bytes": 3667119, "placement_removed": true, "ses": "revc8_m6.ses", "ses_bytes": 419500, "tracks_after": 3383, "tracks_before": 2054, "vias": 344}

```


No numbers in this file are inferred: every field is either measured by the command named above or left null.

## Repeatability

Three independent re-grades of `esp_m6.kicad_pcb` give **shorts 22, 23, 24** with opens 158 every time. The shorts count is not stable across runs because KiCad names a different representative item for the same defect; the verdict (reject) does not depend on which run you read. All three artefacts post-date their generator and the 4/4 test suite passed after them.
