# Peer branch: esc-power

This branch is **yours**. `main` stays the shipped state; work here and tell me the branch
name (or open a PR) when you have a result.

## Contents

| file | what it is |
|---|---|
| `revc8_r6_4mil.kicad_pcb` | the board of record, 3,541,960 B, SHA-256 `E0480FA4E87296E64A5AFB6FE39090BEE36C7D43732AEDAE798E5EBE82C598D5` |
| `revc8_r6_4mil.kicad_pro` | its rules — `kicad-cli` pairs board and project **by stem**, keep them together |
| `PCBWay_BOM.csv` | assembly BOM for the shipped state |
| `peer/HANDOFF.md` | the full brief: state, what is measured dead, the plan, the traps |
| `peer/README.md` | this file's sibling — the peer-facing copy of the brief |

## Baseline

**47 unconnected / 0 violations / 0 shorts / 0 crossings / 0 hand wires**, 4 copper layers,
1.6 mm, ENIG, 295 through vias, minimum drill 0.300 mm. This is the `revc8_r6_4mil` artefact,
not the earlier `revc8_clean_fab` (64 opens) or `revc8_r5_fab` (47 opens before the 4-mil
pass — check the GATE file for which stem you are looking at).

Reproduce before you change anything:

```bash
mkdir -p /tmp/ep && cp revc8_r6_4mil.kicad_pcb revc8_r6_4mil.kicad_pro /tmp/ep/
kicad-cli pcb drc --format json --severity-all -o /tmp/ep/drc.json /tmp/ep/revc8_r6_4mil.kicad_pcb
python3 -c "import json;d=json.load(open('/tmp/ep/drc.json'));print(len(d['unconnected_items']),len(d['violations']))"
```

You should get `47 0`.

## Definition of done for this branch

- A board with **fewer than 47 unconnected rows, zero violations, zero shorts**, and a
  `peer/RESULT.md` stating per net what you closed and how, plus anything you could not
  close and the exact obstacle.
- Do not touch `main`; do not submit anything to a fab house.

## Two things that look like bugs but are design

1. **The phase zones do not reach the driver pins.** `U11`–`U16` phase pads sit 9.5–60 mm
   *outside* their own pour outline; the "phase pours" are short straps on the FET pads, not
   driver-area copper. Growing those zones or lowering their local clearance measured
   neutral three times.
2. **The 15 zone↔pad rows are not a net-assignment fault.** Pad netcode equals zone netcode
   on every row. They are missing copper, so they need real routes, not zone edits.

## What I will do with it

I pull the branch, copy board + `.kicad_pro` into a stem-matched scratch dir, re-run
`kicad-cli pcb drc` myself and only then promote — with the other three boards re-gated in
the same pass (`devboard 0`, `esc-console 68`, `drone-arm 4`, `esc-power 47`).