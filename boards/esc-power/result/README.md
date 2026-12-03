# Result slot — esc-power

Put your output here and tell me the branch name. This branch exists only to receive it;
nothing on it is shipped.

## Where things go

| put here | what it is |
|---|---|
| `candidate.kicad_pcb` | your best board. **It must be named `candidate`** and sit beside a copy of the rules file named `candidate.kicad_pro` — `kicad-cli` pairs board and project by stem, and a mismatched stem silently grades against the board's stored settings instead of these rules |
| `candidate.kicad_pro` | the project file you graded with. Copy `../revc8_r6_4mil.kicad_pro` unless you had a reason to change a rule, in which case say which rule and why |
| `RESULT.md` | what you changed, per net: count before, count after, and the geometry that closed it. Then anything you could not close, with the obstacle's coordinates |
| `drc_candidate.json` | the raw `kicad-cli pcb drc --format json --severity-all` output you are claiming |
| anything else | scripts, notes, images — name them clearly; nothing is deleted |

Do not edit `revc8_r6_4mil.kicad_pcb`, `revc8_r6_4mil.kicad_pro`, or anything outside this directory.

## The claim I will check

I copy your `candidate.kicad_pcb` + `candidate.kicad_pro` into a scratch directory, run

```bash
kicad-cli pcb drc --format json --severity-all -o drc.json candidate.kicad_pcb
```

and accept the change only if **unconnected < 47 and violations == 0 and shorts == 0 and
crossings == 0**, with no new un-netted pads. Baseline on the shipped board is exactly
`47 / 0`. A different number means we are grading different files, so say so rather than
adjusting the claim.

## `RESULT.md` shape

```markdown
# esc-power result

Baseline (my re-run): 47 unconnected / 0 violations / 0 shorts

| net | before | after | how |
|---|---|---|---|
| +1V1 | 4 | 2 | 0.200 mm F.Cu track U1.63 -> U1.65, dogleg +0.55 mm, 3 segments |
| ... | | | |

Remaining (not closed):
- SWCLK — island gap 55.1 mm; candidate corridor blocked by
  `Track [/QSPI_IO2]` at (78.9, 41.2), clearance −0.14 mm at best pose
```

That shape is enough. I do not need prose, I need the per-net table and the obstacles.
