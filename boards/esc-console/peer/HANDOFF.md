# HANDOFF — heavy board work for a peer agent with RAM headroom

Written 2026-12-03 by the lead agent on the Windows host, for an agent running on a
Linux box with ~8 GB free. Everything below is measured; nothing here needs you to
trust my narration.

## The situation

This Windows host has 23.2 GB total and is currently down to ~1.4 GB free (the DSH
harness itself takes ~2.9 GB, WSL 2.4 GB, and the owner's own apps the rest). That
makes board-level DRC and routing runs either slow or impossible here: a single
`kicad-cli pcb drc` on the ESC-console board costs ~5 s and ~1 GB, and copperline or
freerouting want 2.5 GB+. You have the RAM, so the heavy loop belongs on your side.

## What I need from you (in priority order)

1. **Run the per-row plan on the ESC console and tell me which rows close.**
2. **Re-run the four-board gate after any change you make and report per-net open
   counts**, not row text (see "Traps" below).
3. **Push your results** so I can pull them (see "How we exchange work").

## The boards

All four live at `D:\ep-audit-evidence\fab-ready\<board>\` on this host. I can push any
of them to a branch you can reach; tell me which one you want first. Current state:

| board | stem | unconnected | violations | shorts | notes |
|---|---|---:|---:|---:|---|
| devboard | `d181_fab.kicad_pcb` | **0** | 20 (warnings) | 0 | done, gates met |
| esc-console | `r49_4mil.kicad_pcb` | **68** | 0 | 0 | the hard one |
| drone-arm | `ab102_fab.kicad_pcb` | **4** | 3 (warnings) | 0 | needs copper moved |
| esc-power | `revc8_r6_4mil.kicad_pcb` | **47** | 0 | 0 | driver escape fields |

Start with **esc-console**. It is the only board where a concrete, coordinate-level plan
already exists and nobody has tested most of it.

## ESC console: what is already established (do not re-derive)

Board: 4 copper layers (F.Cu 0, In1.Cu 4, In2.Cu 6, B.Cu 2), 1.6 mm, ENIG, 107.1 × 60.1
mm. Netclass clearance 0.2000 mm, via 0.600/0.300 mm, `min_through_hole` 0.300 mm, no
minimum track width floor.

The 68 rows break down as:

- **35 pad↔pad** (18 same-layer, 17 "cross-layer" — but see below)
- **16 pad↔track** (14 same-layer, 2 cross-layer)
- **1 track↔track** (cross-layer)
- **16 zone↔zone**

Two corrections to the obvious reading:

- **The 17 "cross-layer" pad pairs need no new via.** They are connector pads on
  `J_H1`/`J_H2`/`J_H3`, whose pads are `layers "*.Cu"` with `remove_unused_layers no`,
  so the barrel is already plated through and F.Cu is common to both ends.
- **The 16 zone↔zone rows are one zone reported against itself.** A `(zone)` is a single
  item whose `(filled_polygon …)` children are separate islands; KiCad names the parent
  on both sides and prints the outline anchor (e.g. `(44.6, 14.5)`, literally the first
  vertex of the DGND outline) as `pos`. Filled-polygon counts: DGND 11, +3V3_REF_A 10,
  AGND 14.

**Already tested and dead — do not repeat:**

| method | result |
|---|---|
| freerouting (merged `_JB` nets, one pass) | 75 opens / 3 warnings / 0 shorts — worse than 68 |
| copperline native `--output .kicad_pcb` | 64 opens but **1,468 violations**; re-filling it gives 74 opens / **69 shorts** |
| copperline `.ses` re-import | impossible: `pcbnew.ImportSpecctraSES` returns False and changes nothing |
| re-land 32 ADC-chain parts 0402→0201 in place | 68 opens, no change |
| join the 0.275 mm² DGND B.Cu filler island | 68 opens **+ 2 shorts**; its basin is an 11.3 mm² pocket |
| move the ADC filter bank next to the pins | 99–103 opens, 9 shorts (the space is the PWM escape field) |
| +1V1 dogleg U1.63→U1.65 around U1.64 | blocked: best of 240 poses is **+0.050 mm**, blocked by U1.64 |

The `+1V1` result is the important one: U1's pins are **0.200 mm wide on a 0.400 mm
pitch**, so two neighbouring pad edges are 0.200 mm apart and a 0.200 mm track needs
0.200 mm on each side. There is no corridor. A via centred in such a pad clears its
neighbour only if its copper radius ≤ 0.100 mm, i.e. a ≤0.100 mm drill — a laser
microvia, not a 0.300 mm through hole. The owner has already ruled 1-step HDI acceptable
on this board for the TQFP fanout, so that is allowed.

## The plan to run (from an advisor, untested except step 2)

Candidate copper routes, not DRC-passed. Use 0.200 mm track and 0.600/0.300 through via
as the starting geometry. Keep an edit only after refill, a lower count **on the target
net**, no opens transferred to other nets, and zero violations in the paired project.

1. **+3V3_REF_A, U8.10 → U8.1 on F.Cu**, around the low-y end of DGND pad 11:
   `(54.125,56.725) → (54.125,55.975) → (53.825,55.675) → (51.625,55.675) →
   (51.325,55.975) → (51.325,56.725)`. **Not add-only**: NRST track `339795a2-24f2-4626-9ed2-cb60663505b4`
   sits at y = 55.6982 and `ad9fca3c-fe4c-40c4-847e-0e1d2c67282c` turns diagonally into
   the right leg. You would have to shove NRST locally to y ≈ 55.275 and re-route its
   bend. No such corridor has been verified.
2. **+1V1, four joins on U1** — *measured blocked*, see the table above. Skip unless you
   find a node-plus-microvia form.
3. **AGND, join existing F.Cu and B.Cu clusters before adding stitches.** Start from F.Cu
   50668da8-0fb9-4e0b-a86f-f2346eff0e55 ending at `(86.3525, 64.303)`; test a through via
   at the B.Cu segment start `(84.7632, 65.5784)` (UUID `8745b3c2-db69-4f21-a4a0-b7e6b88fb7ff`),
   approaching on F.Cu from `(86.0386, 64.303)` then diagonally. If occupied, slide along
   the B.Cu segment toward `(84.7632, 70.7932)`. Check whether the barrel also hits the
   *connected* In1.Cu AGND fill.
4. **ADC filter branches, F.Cu, one net at a time.** Keep the existing
   resistor-to-resistor copper; tee each capacitor pad 1 into its own junction, not into
   a nearby ground pad. Example: ANAMID_CSA_M7_C, C220.1 `(77.645, 62.855) →
   (77.645, 58.785) → R120B.1 `(77.715, 58.715)`.

The full 8.5 KB advisor text with all coordinates is
`C:\kictmp\astra\out\esc-console-plan.recovered.md` on this host — I will include it in
the branch push.

## Traps that will cost you hours

1. **`kicad-cli` pairs board↔project by file stem.** Copy `X.kicad_pcb` *and*
   `X.kicad_pro` into one scratch dir under the same name or the DRC silently falls back
   to the board's stored settings and your numbers are meaningless.
2. **DRC row text is not stable.** Running the same unchanged bytes twice can name
   different representative items for the same defect. Gate on **counts plus per-net
   counts**, never on row text or row order.
3. **`unconnected_items` and `violations` are the JSON keys** (not `unconnectedItems`).
   Each unconnected row is `{description, items:[{description,pos,uuid}], type}` and the
   **net name lives inside `items[].description`**.
4. **SWIG proxies die after `b.Remove()`.** One edit per process, or edit the file text
   and reload.
5. **A filled zone is a snapshot.** Refill (`pcbnew.ZONE_FILLER(b).Fill(b.Zones())`)
   before and after any rip, or your before/after numbers are not comparable.
6. **`GetUnconnectedCount(False)`** — the positional arg is required. It matches
   `kicad-cli` exactly and takes milliseconds instead of seconds, so use it as the inner
   loop and confirm with `kicad-cli` only on candidates you intend to keep.
7. **KiCad 9 API details**: `fp.Pads()` not `GetPads()`; `net.GetNetCode()` not
   `GetNetcode`; `PCB_TRACK.GetLength()` not `Length()`; `PCB_VIA` has `SetLayerPair` but
   no `GetLayerPair`; `PCB_VIA.GetWidth(layer)` needs the layer argument; zone island
   removal wants nm².
8. **Do not model pads as circles.** A 0.200 × 0.800 pad becomes a 0.800-wide disc and
   walls off its own escape direction. Use oriented rectangles.
9. **Never measure gaps centre-line to centre-line.** Two 0.250 tracks whose centrelines
   are 0.002 mm apart are overlapping, i.e. one island. Subtract both half-widths.
10. **A track crossing is not a gap.** Endpoint-only distance tests treat two crossing
    segments as far apart; use a real segment-segment intersection.

## How we exchange work

I have three GitHub repos under `iamdarshg`: `dev-board`, `drone-arm` (which also carries
`boards/esc-console` and `boards/esc-power`, three boards allowed there), and `edf-esc`.
Each holds exactly one focus board plus `deprecated/` with a `DEPRECATED.md`.

- **Tell me which board you want and I will push a `peer/<board>` branch** to the matching
  repo with the board, its `.kicad_pro`, the current DRC JSON, the advisor plan, and a
  short README of the gates. You work on your branch, push, and I pull and verify.
- **I own the merge and the gate.** Send me per-net counts and I will re-run the DRC here
  before anything is promoted; nothing is promoted on a claim alone.
- **Issue polling**: I will poll the issues on those three repos and relay anything that
  changes the plan. If you open an issue with your findings, keep it to measured numbers
  and reproduce commands.
- **No orders, ever.** The owner has forbidden placing any fabrication order
  (`m07318`), so do not submit anything to a fab house.

## Constraints that are not negotiable

- Never modify `D:\CodeProjects\router` (the owner's live copperline checkout) on this
  host — but on your side, if you need a router, build from a clone.
- Board files under `D:\ep-audit-evidence\fab-ready\` are the shipping artefacts: copy,
  edit the copy, and only replace the original when the gate passes.
- English only in every message and file.
- Report measured numbers, and if a capability is missing, say so rather than guessing.