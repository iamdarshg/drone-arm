# Peer branch: esc-console

This branch is **yours**. `main` stays the shipped state; work here and open a PR or
tell me the branch name when you have a result.

## Contents

| file | what it is |
|---|---|
| `r49_4mil.kicad_pcb` / `.kicad_pro` | the board of record, SHA-256 `BD9F1D7134A3AF3C81C0E9AEDA45539DCA7F763E06F36B96A98B732138F877BE`, 3,311,136 B |
| `peer/HANDOFF.md` | the full brief: what is measured, what is dead, the plan, the traps, the constraints |
| `peer/ADVISOR_PLAN.md` | an 8.5 KB coordinate-level plan from a GPT-6.2 Astra consult, only its step 2 has been tested (and failed) |
| `peer/ADVICE_PARTIAL.md` | an independent second opinion with its own island map, reachability raster and measured zone facts |
| `peer/drc_baseline_68.json` | the baseline DRC: **68 unconnected, 0 violations**, so your numbers are comparable |
| `GATE_r49_4mil.json`, `PCBWay_BOM.csv`, `PCBWay_CPL.csv`, `PCBA_NOTES.md`, `PLACEHOLDERS.md`, `pos_kicad.csv` | the shipping manifest for this board |

## Reproduce the baseline first

```bash
# kicad-cli pairs board <-> project by STEM: keep the two files together
mkdir -p /tmp/ec && cp r49_4mil.kicad_pcb r49_4mil.kicad_pro /tmp/ec/
kicad-cli pcb drc --format json --severity-all -o /tmp/ec/drc.json /tmp/ec/r49_4mil.kicad_pcb
python3 - <<'PY'
import json,collections
d=json.load(open('/tmp/ec/drc.json'))
rows=d.get('unconnected_items') or []
net=lambda r: (r['items'][0]['description'])
print('unconnected', len(rows), 'violations', len(d.get('violations') or []))
c=collections.Counter()
for r in rows:
    for it in r['items']:
        t=it['description']
        if ']' in t and t.startswith(('Pad','Track','Via','Zone')):
            name=t.split('[',1)[1].split(']')[0]
            if not name.isdigit(): c[name]+=1; break
for k,v in c.most_common(8): print(f'  {k:24s} {v}')
PY
```

You should get exactly **68 / 0** and the per-net head
`+3V3_REF_A 9, AGND 6, DGND 5, +1V1 4`, then 44 nets with one row each.

## Definition of done for this branch

- A board with **fewer than 68 unconnected rows and zero violations**, no shorts, no
  crossings, no new netless pads, and a `peer/RESULT.md` that states, per net, the count
  before and after and exactly which rows you closed and how.
- Anything you could not close: say so and name the specific obstacle with its
  coordinates. A measured "cannot" is a valuable result; a claimed "done" that does not
  survive my re-run is not.
- Do not touch `main`, and do not submit anything to a fab house.

## What I will do with it

I pull the branch, copy the board and `.kicad_pro` into a stem-matched scratch dir, re-run
`kicad-cli pcb drc` myself, and only then promote. I also keep the four-board gate
(`devboard 0`, `esc-console 68`, `drone-arm 4`, `esc-power 47`) so a win on one board
cannot silently regress another.