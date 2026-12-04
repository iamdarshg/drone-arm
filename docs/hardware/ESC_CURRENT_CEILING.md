# ESC current ceiling: which six-motor board is closest to 400–450 A, and what closes the gap

**Status:** analytical result, not a measurement. Every number here is a lumped
thermal calculation over datasheet parameters and copper areas measured from the
board files. Nothing has been built, powered, or probed. The geometry is real;
the junction temperatures are a model. Section 9 maps every figure to the script
that produces it.

**Scope note:** `edf-esc` was dropped from this task by explicit instruction. It
is a 98 × 58 mm two-channel board and cannot express a six-motor topology. All
three boards below are six-motor.

**Revision note:** an earlier draft quoted 415 A, then 192 A, as the `esc_esc`
ceiling. Both are retracted. The first modelled the gate edge as an RC constant
(36 ns) when the DRV8353 is a current-source driver. The second kept that
insight but charged the full gate charge twice per cycle and then quoted one
corner of the resulting uncertainty as if it were the answer. What replaced them
is a bracket spanning a 9× range in switching power, with every conclusion
required to survive both ends. Section 2 records both errors because both
flattered a design in a different direction — the first said the boards nearly
pass, the second said they fail by 3×.

---

## 1. The short answer

**No six-motor board in this repository reaches 400–450 A as built, in still
air** — except that `esc_esc` comes within the model's own uncertainty of the
floor. The honest number is a bracket rather than a point:

| board | worst phase node | ceiling at 150 °C, still air | best-case Tj @425 A |
|---|---|---|---|
| **esc_esc** | 1317.9 mm² | **387 A** best → 109 A worst | **178 °C** best → 530 °C worst |
| esc_rev_b | 256.8 mm² | 337 A → 87 A | 212 °C → 650 °C |
| revc8 | 153.3 mm² | 294 A → 71 A | 252 °C → 792 °C |

The optimistic corner of `esc_esc` reaches **387 A**, which is **96.9 % of the
400 A band floor** — close enough that the pass/fail question turns entirely on
how long the gate edge takes, which is unmeasured here. The pessimistic corner
reaches 109 A. Section 2 pins that question down and gives the full gradient.

**Read the >175 °C figures as "far past the rating", not as predictions.** The
`R_DS(on)` curve is clamped at its 175 °C value, so every temperature above the
rating understates resistance and therefore *understates* the real junction
temperature. The model is conservative in the only direction that matters for a
pass/fail claim; it is not a forecast of what the silicon reaches before failing.
Likewise `A_total` is the **sum of all six motors at full load**, not a
single-channel figure.

**With a heatsink the answer becomes yes, and the requirement is specific.**
Holding Tj ≤ 150 °C at 425 A demands `θ_sink ≤ 0.205 K/W` at the pessimistic
edge. A 0.20 m² extrusion with h ≥ 40 W/m²K meets it at **113.5 °C including the
thermal interface material** (95.3 °C at h = 60). The same sink on 0.09 m²
*cannot* meet it — 184.7 °C at the pessimistic edge — so the sink has to be a
real one, not a plate bolted to the board.

| change | cost | Tj @425 A (LOW / HIGH) | verdict |
|---|---|---|---|
| **0.20 m² finned sink + forced air h≥40** | mechanical, mandatory | **55.4 / 113.5 °C** | **passes both ends** |
| big sink + fan h=60, 0.20 m² | mechanical | 51.6 / 95.3 °C | passes, more margin |
| finned sink + forced air, only 0.09 m² | mechanical | 70.0 / 184.7 °C | fails pessimistic end |
| second FET per position | re-layout, 50–61 % of board | 125 / 485 °C | works only at the fast edge; unaffordable |
| drop f_sw to 2 kHz | free | 116 / 173 °C | still fails pessimistic |
| add phase copper | — | no effect | already saturated at 40 K/W |

**This band is above the repository's own specification.**
`REV_B_ARCHITECTURE.md` lines 18–19 define 60 A continuous per motor channel =
**360 A aggregate**. 400–450 A is 11–25 % above that. The question is therefore
"what would 400–450 A cost on top of a design that was already re-gated for
360 A", not "which board is behind spec".

**The repository already knew a spreader was required.** `VALIDATION_MATRIX.md:103`
lists as a release gate *"60 A thermal soak with production heat spreader and
airflow"* — i.e. the design basis itself assumes a heat spreader plus airflow at
the **lower** 360 A number. This document's conclusion that a bare board cannot
carry the load is not a new requirement; it quantifies one the project had
already written down and then not carried into the thermal scripts.

---

## 2. The gate edge, and why the answer is a bracket

This section is the load-bearing one. Everything in Section 1 follows from it.

The DRV8353 is **not** a voltage source behind a resistor. TI's product page
lists "50-mA to 1-A peak source current, 100-mA to 2-A peak sink current" and
"adjustable slew rate control", i.e. a programmable current source. So the edge
time is

```
t_edge = Q / I_drive
```

and both terms are uncertain.

**The charge `Q`.** The datasheet quotes four numbers that do not agree, because
they use different integration windows:

| figure | value | window |
|---|---|---|
| `Qgd` | 34 nC | Miller plateau only — the voltage-commutation interval |
| `Qsw` | 51 nC | switching interval, Infineon's definition |
| `Qgs + Qgd` | 87 nC | both commutation phases, current rise + voltage fall |
| `Qg` | 168 nC | whole gate, includes the overdrive tail after the device is on |

`Qg` overstates the loss window (the tail happens with Vds already near zero);
`Qgd` understates it (it ignores the current-rise interval where Vds is still at
the full bus). The defensible range is roughly `Qgd` to `Qg`.

**The drive current.** Programmable. 1.0 A is the maximum, 0.5 A a conservative
setting.

Together: `t_edge` spans **34 ns to 336 ns**, a 9.9× range. Switching power at
425 A spans **1.098 W to 9.901 W**, a 9.0× range, against a conduction term of
2.093 W at 150 °C.

| corner | t_edge | P_sw | share of device loss |
|---|---|---|---|
| LOW — `Qgd` 34 nC / 1.0 A | 34 ns | 1.098 W | 34 % |
| `Qsw` 51 nC / 1.0 A | 51 ns | 1.594 W | 43 % |
| MID — `Qgs+Qgd` 87 nC / 1.0 A | 87 ns | 2.643 W | 56 % |
| `Qgs+Qgd` 87 nC / 0.5 A | 174 ns | 5.179 W | 71 % |
| HIGH — `Qg` 168 nC / 0.5 A | 336 ns | 9.901 W | 83 % |

Conduction alone is 2.093 W. So at the optimistic end switching is *smaller*
than conduction, and at the pessimistic end it is 4.7× larger. A single point
estimate anywhere in that range is a guess wearing a decimal point.

**What that does to the verdict.** The ceiling follows the edge time directly,
and the gradient is the honest headline:

| t_edge | basis | ceiling on `esc_esc` | vs the 400 A floor |
|---|---|---|---|
| 34 ns | `Qgd` / 1.0 A | 387 A | 96.9 % |
| 51 ns | `Qsw` / 1.0 A | 350 A | 87.5 % |
| 87 ns | `Qgs+Qgd` / 1.0 A | 285 A | 71.3 % |
| 174 ns | `Qgs+Qgd` / 0.5 A | 187 A | 46.8 % |
| 336 ns | `Qg` / 0.5 A | 109 A | 27.2 % |

That is a factor of **3.56** in the answer. At the fast edge `esc_esc` sits
**3.1 % below the 400 A floor — inside the model's own uncertainty.** So the
honest statement is not "it misses 400 A" but **"whether it misses 400 A cannot
be decided without measuring the gate edge."** That measurement is a double-pulse
test the repository already lists as outstanding (`VALIDATION_MATRIX.md:101`),
and it is the highest-value bench measurement this analysis identifies.

The 34 ns corner passed a feasibility check against the hardware, so it is not
free-floating: with `Rg,ext = 2.2 Ω` and `Rg,int = 1.4 Ω` the gate loop drops
`1 A × 3.6 Ω = 3.6 V`, leaving `10 − 4.4 = 5.6 V` of headroom at the Miller
plateau, so a 1 A source is reachable (up to 1.56 A). `IDRIVE` = 1.0 A is the
DRV8353's maximum, so the fast edge is the best case the silicon allows, not a
wish.

**A correction worth recording.** The draft before this one computed
`t = Qg/IDRIVE = 168 ns` and then applied it to both edges of the cycle, which
charges the gate twice. A clamped inductive turn-on has two distinct phases —
current rise with Vds still at Vbus, then voltage fall with current already at
I — and the energy is `0.5·Vbus·I·t` for each. Applying one `t` to both and
also charging a full `V·I·t` is double counting. Both edges are now explicit in
the code (`* 2.0` on a single `0.5·V·I·t`), not inherited from a convention.

**Control that ties this to the repo.** `REPORT.md` §14.5–§14.6 reaches 255 °C
still air / 63 °C into a sink, and its arithmetic reproduces exactly:

| check | recomputed | report |
|---|---|---|
| P_sw = 0.5·50·50·275e-9·10e3 | 3.438 W | 3.44 W |
| P_cond = (50/√2)²·2.083 mΩ | 2.604 W | 2.60 W |
| still air = 40 K/W · 5.39 W + 40 °C | 255.6 °C | 255 °C |
| sink = 60 °C + 0.55 · 5.39 W | 62.97 °C | 63 °C |
| board total = 104 + 113 + 4.4 | 221.4 W | 221 W |

So `REPORT.md` did analyse switching loss — an earlier draft of this document
wrongly said it had not — and reached the same qualitative verdict. It uses one
`0.5` over a 275 ns interval that already contains both edges; this document
splits the interval and charges a `0.5` for each, which is the conservative
reading of the same physics. At its operating point that difference is 2.03×,
and it is stated here rather than buried, because it is the kind of factor that
decides a pass/fail verdict.

---

## 3. The model, and what it assumes

Lumped, steady-state, one node per switch position. Per device:

```
P_cond = I_dev² · R_DS(on)(Tj)
P_sw   = [0.5·Vbus·I_dev·t_edge·2 + 0.5·Qoss·Vbus] · f_sw
Tj     = Ta + θ_path · P_dev
```

Fixed inputs: `Vbus = 50.4 V` (12S LiPo max charge, `REV_B_ARCHITECTURE.md:16`),
`f_sw = 20 kHz` (`REV_B_ARCHITECTURE.md:21`), `Rg,ext = 2.2 Ω` (measured, present
on all 36 gates), `Ta = 40 °C` (`REPORT.md` §14.6), `Tj,max = 175 °C`, design
target `Tj ≤ 150 °C`.

Band convention: 400/425/450 A **total across six motors** is
38.490/40.896/43.301 A phase RMS per motor via `A_total = I_ph·√3·6`. The device
carries `I_dev = I_ph/√2` = 27.217/28.918/30.619 A RMS. That factor is derived,
not asserted: integrating the six-step waveform over 360 000 samples gives
`I_rms_line/Im = √(2/3)`, `I_sw_rms/Im = √(1/3)`, and the ratio `1/√2` exactly.
The 2/3 conduction duty and the `√(2/3)` RMS factor cancel; they are not two
corrections to stack.

**This mapping checks out against the requester's own stated bus current.** The
band was specified as "phase RMS current, so bus ≈ 55–62 A per motor". Taking
the DC-link current as `√2·I_ph` — the standard three-phase-inverter
approximation — this mapping gives **54.43–61.24 A per motor**, within about 1 %
of the stated range. The alternative strict six-step average (`√(3/2)·I_ph`)
would give 47.14–53.03 A and would *not* match, which is what identifies the
convention being used. A useful identity falls out of it:

```
I_dev = I_ph/√2 = bus/2
```

so at 425 A total each device carries 28.918 A, and the bus is 57.84 A per motor.

*Which* RMS matters, and this is a real fork: if `I_ph` means the **fundamental**
RMS (FOC-style spec) rather than the rectangular six-step RMS, `I_dev` is 9.3 %
**lower**. This document uses the rectangular reading, which is the conservative
choice, and says so.

`R_DS(on)(Tj)` is interpolated from a 47-point digitised curve
(`work/curves/rds_curve.csv`, `k(150) = 1.7877`, `k(175) = 2.0064`) anchored to
the datasheet's 1.4 mΩ max at 25 °C.

`θ_JA` for the bare package is the datasheet's own area rule — linear in `1/A`
between 150 mm² → 62 K/W and 600 mm² → 40 K/W, clamped at both ends
(`work/revc8/scripts/fet_thermal.py:40-52`). Worst phase node per board,
measured from the board file: 1317.9 mm² (`esc_esc`, `/M6_PHASE_C`), 256.8 mm²
(`esc_rev_b`, `/M3_PHASE_B`), 153.3 mm² (revc8, `M1_PHB`).

**Known limitation:** `esc_rev_b` has zero `(segment`, zero `(zone` and zero via
records — it is placement only. Its 256.8 mm² node is pad metal, so its junction
numbers describe a board that has not been routed and must not be quoted as a
result for that board as-built. It appears in the tables for completeness only.

---

## 4. Where the loss is at 425 A

At 425 A total (40.896 A phase RMS, 28.918 A per device):

| term | LOW | MID | HIGH |
|---|---|---|---|
| conduction at Tj 150 °C | 2.093 W | 2.093 W | 2.093 W |
| switching | 1.098 W | 2.643 W | 9.901 W |
| **per device** | **3.191 W** | **4.736 W** | **11.994 W** |
| **board, 36 devices** | **114.9 W** | **170.5 W** | **431.8 W** |

`REPORT.md` §14.6 quotes 221 W for the same board at 50 A DC per motor
(= 40.82 A phase RMS, 424 A total), which sits between this document's MID and
the next corner up. The difference is both the edge convention (§2) and the
junction temperature used for conduction (its 125 °C and 2.310 mΩ versus
150 °C and 2.537 mΩ here). Both are the same model at different assumptions.

---

## 5. The frequency lever cannot substitute for cooling

`esc_esc`, still air, 425 A total:

| f_sw | Tj LOW | Tj HIGH |
|---|---|---|
| 20 kHz | 178 °C | 530 °C |
| 16 kHz | 165 °C | 451 °C |
| 12 kHz | 150 °C | 372 °C |
| 10 kHz | 143 °C | 332 °C |
| 8 kHz | 136 °C | 292 °C |
| 6 kHz | 129 °C | 253 °C |
| 4 kHz | 122 °C | 213 °C |
| 2 kHz | 116 °C | 173 °C |

Even at 2 kHz — below any usable BLDC range, audible, and with current ripple
that would swamp the 0.5 mΩ shunt sensing — the pessimistic case still exceeds
150 °C. **So lowering f_sw cannot substitute for a cooling path.** It trims a
case that is already being cooled, which is why it appears as a refinement in
Section 6 and not as a fix.

---

## 6. What the cooling path has to be

The TOLT/PG-HDSOP-16 is top-side cooled: the drain pad (10.2 × 7.0 mm) conducts
up through the package to a sink, so once a sink exists the board pour stops
mattering. All 36 devices heat **one shared sink**:

```
Tj = Ta + θ_sink · P_board + RthJC · P_dev + R_TIM · P_dev
```

`P_board`, not `P_dev` — the first version of this model gave each device its own
full sink. The `n=1` identity check reproduces the plain model exactly
(42.916439 °C both ways, difference 0.00e+00), and an independent 36-node
star-network solve agrees with the two-term form to 2.45e-11 K. The
double-counting error it guards against would have read 155.61 °C against the
correct 89.30 °C, so the two are easy to tell apart.

**Required `θ_sink` at 425 A to hold 150 °C**, including `RthJC` = 0.4 K/W and the
interface material:

| corner | P_dev | P_board | θ_max | h needed on 0.20 m² |
|---|---|---|---|---|
| LOW 34 nC/1.0 A | 3.191 W | 114.9 W | 0.9074 K/W | 5.5 |
| `Qsw` 51 nC/1.0 A | 3.687 W | 132.7 W | 0.7788 K/W | 6.4 |
| MID 87 nC/1.0 A | 4.736 W | 170.5 W | 0.5951 K/W | 8.4 |
| MID 87 nC/0.5 A | 7.272 W | 261.8 W | 0.3702 K/W | 13.5 |
| **HIGH 168 nC/0.5 A** | **11.994 W** | **431.8 W** | **0.2047 K/W** | **24.4** |

**The binding requirement is `θ_sink ≤ 0.205 K/W`**, i.e. `h·A ≥ 4.88 W/K`.
Natural convection is h = 7–8 W/m²K, so on 0.09 m² it delivers 0.7–1.6 W/K and
**misses by 3–7×.** Forced air is mandatory. This reproduces `REPORT.md` §14.6's
conclusion from a different direction.

| cooling path | θ_sink | Tj LOW | Tj HIGH |
|---|---|---|---|
| bare board, natural convection h=7, 0.09 m² | 1.587 | 243.2 °C | 761.9 °C |
| finned, natural convection h=8, 0.09 m² | 1.389 | 218.6 °C | 674.6 °C |
| finned + forced air h=40, 0.09 m² | 0.278 | **70.0 °C** | **184.7 °C** |
| **finned + forced air h=40, 0.20 m²** | **0.125** | **55.4 °C** | **113.5 °C** |
| big sink + fan h=60, 0.20 m² | 0.0833 | 51.6 °C | 95.3 °C |

Note the third row: a h=40 sink on 0.09 m² passes optimistically (70 °C) and
fails pessimistically (184.7 °C). Sink **area** is as important as airflow,
because the 0.09 m² case sits right at the requirement and the uncertainty in
the edge time is 9×. The 0.20 m² row passes at both ends with margin.

**A sizing note that matters.** Once a top-side sink exists, the model loses its
area term entirely — `θ_JA` represented heat leaving through the board pour, and
the heat now leaves upward instead. So with a sink, `Tj` depends only on
`θ_sink`, `RthJC`, `R_TIM` and `P_dev`, and **all three boards converge on the
same number.** Copper area (387 A versus 294 A) separated them only in the
still-air case; it is not a differentiator once the cooling path is fixed. What
sized extrusions actually give, at the pessimistic corner:

| extrusion (fin area estimate) | area | h=25 | h=40 | h=60 |
|---|---|---|---|---|
| 100 × 100 × 40 mm, 8 fins | 0.11 m² | 222 °C | 161 °C | 125 °C |
| 100 × 150 × 50 mm, 10 fins | 0.22 m² | **139 °C** | **109 °C** | 92 °C |
| 120 × 200 × 60 mm, 12 fins | 0.42 m² | 100 °C | 85 °C | 77 °C |
| off-the-shelf 120 mm tower | 0.35 m² | 109 °C | 90 °C | 80 °C |

A 100 × 100 × 40 block is **not enough** at modest airflow — it carries
431.8 W across a 1963 W/m² loading and needs h = 25 to hold 222 °C. The
100 × 150 × 50 class is the smallest of these that works at natural-convection-
assisted airflow. These are `1/(h·A)` estimates on the fin area; a real
extrusion's fin efficiency will be worse than 1, so treat this as the optimistic
end of the mechanical requirement, not a purchase order.

**Interface material is included above** and was previously omitted: 25 µm at
1 K·cm²/W over the 71.4 mm² pad is `R_TIM = 1.4006 K/W`, adding 4.5 K at the
optimistic end and 16.8 K at the pessimistic one. At the pessimistic end that is
most of the margin against 150 °C and it should not be dropped when selecting a
sink.

---

## 7. Doubling the FETs: measured, and it does not fit

`REPORT.md` §14.5 refuses 72 devices on area grounds: *"about 6,340 mm² = 34 % of
the board (36 today are 17 %), which does not fit."* The conclusion is right; the
number understates it. Measured from the board, the FET courtyard is
**10.60 × 14.80 = 156.9 mm²** (pad metal alone 146.6 mm² over 26 pads).
`REPORT.md`'s 6,340 mm² for 72 devices implies 88 mm²/device — the body, not the
courtyard, so it is low by ~1.8×.

| board outline | 36 devices | 72 devices |
|---|---|---|
| revc8 151.77 × 122.55 = 18 599 mm² | 5 648 mm² (30.4 %) | **11 295 mm² (60.7 %)** |
| esc_rev_b 150 × 150 = 22 500 mm² | 5 648 mm² (25.1 %) | 11 295 mm² (50.2 %) |
| esc_esc 246 × 296 = 72 816 mm² | 5 648 mm² (7.8 %) | 11 295 mm² (15.5 %) |

So doubling is rejected on measured geometry with a bigger margin than the repo
claimed. It is also thermally less useful than it looks, and this is the result
that changes the recommendation:

**Paralleling divides conduction loss but NOT switching loss.** Switching energy
per device is `0.5·Vbus·(I/n)·t` per edge, so `n` devices sum to
`Vbus·I·t` per cycle — `n` cancels exactly and the board total is invariant. The
table below isolates that edge term; `Qoss` is a separate per-device energy
(`0.5·Qoss·Vbus` each, so it *adds* 0.107 W per device rather than cancelling),
which makes the true switching total grow slightly with `n` and strengthens the
conclusion rather than weakening it:

| n per position | conduction per device | conduction, total | switching per device (edge) | **switching, total (edge)** | + Qoss total | true switching total |
|---|---|---|---|---|---|---|
| 1 | 2.093 W | 2.093 W | 9.794 W | **9.794 W** | 0.107 W | 9.901 W |
| 2 | 0.523 W | 1.047 W | 4.897 W | **9.794 W** | 0.215 W | 10.009 W |
| 4 | 0.131 W | 0.523 W | 2.449 W | **9.794 W** | 0.429 W | 10.224 W |
| 8 | 0.033 W | 0.262 W | 1.224 W | **9.794 W** | 0.859 W | 10.653 W |

Conduction per device falls as `1/n²` (the current it carries is `I/n`) and the
conduction total as `1/n`; the edge term does not fall at all, and `Qoss` rises.
At the pessimistic corner switching is 83 % of device loss, so paralleling can
only shrink the remaining 17 %:

| n per position | Tj @425 A, worst phase node, LOW corner | HIGH corner |
|---|---|---|
| 1 | 177.9 °C | 530.0 °C |
| 2 | 125.1 °C | 485.1 °C |
| 3 | 115.9 °C | 473.1 °C |
| 4 | 114.0 °C | 469.2 °C |
| 8 | 122.5 °C | 474.0 °C |

At the fast edge `esc_esc` gains 53 K from doubling. At the slow edge it gains
45 K and then **stops** — 530 °C to 469 °C and no further, with the curve turning
back up past n = 6 as `RthJC` per die starts to matter. So **doubling is a fix
for conduction, and conduction is not what is failing at the slow edge.** If the
gate edge really is ~336 ns, no number of parallel FETs rescues this board; only
a shorter edge or a heatsink does. That is stated plainly because "add more FETs"
is the intuitive answer and it is wrong for the binding case.

---

## 8. What I verified, and what I did not

**Verified by running:**
- Every board's DRC, each in an isolated directory beside its own `.kicad_pro`.
- Copper area at each worst phase node, by text parse with a population guard
  that refuses to conclude when the parse returns zero records.
- The `R_DS(on)` curve against its CSV (`k(25)`, `k(100)`, `k(150)`, `k(175)`).
- All of `REPORT.md`'s §14.5/§14.6 arithmetic reproduces (§2 table).
- `I_dev = I_ph/√2` by numerical integration of the six-step waveform, cross-
  checked against the repo's own `I_dc/√3` convention to 1e-9.
- The shared-sink model against an independent 36-node network solve (2.45e-11 K),
  and its `n=1` limit against the plain model (0.00 K).
- The FET courtyard, and the area percentages that follow from it.
- `Rg,ext = 2.2 Ω` on all 36 gates of both boards — 36 parts valued `2.2` on
  each board, counted from the `.kicad_pcb`. (The `100k` gate pulldowns also
  exist, 66 on `esc` and 67 on `rev_b`; the counts differ, so they are reported
  as measured rather than assumed per-gate.)
- Every switching-loss corner against its own hand arithmetic, including that
  `t_edge(Qgd 34 nC, 1.0 A) = 34 ns` and not the 87 ns an earlier `p_sw` helper
  silently computed because it added `Qgs` to its own argument.
- **Every figure in this document is gated by a script that parses the document
  itself.** `build/audit_doc2.py` extracts each quoted number from the prose and
  tables and re-derives it with a different solver (bisection on the residual
  rather than the model's fixed point) in 183 checks, exiting non-zero on any
  disagreement. It reports how many rows it parsed from each table and fails if
  that count is short, so an empty parse cannot pass as agreement.
  **Its negative controls were run, not assumed**: 20 single-cell mutations
  across all seven tables (387→386 A, 530→531 °C, 2.643→2.743 W, 9.794→9.894 W,
  0.2047→0.2157 K/W, 30.4→30.9 %, and so on) were each applied, caught by the
  gate, and reverted — 20 of 20. An earlier version of this audit failed 5 of
  those 20 because it compared the model against literals typed into itself
  rather than against the document; that is precisely the failure it exists to
  prevent, and it was found by running the controls, not by reading the code.

**Not verified:**
- **Nothing has been run on hardware.** No bench measurement of switching loss,
  no thermocouple, no double-pulse test. `REPORT.md` §17.5 lists the same gap.
  The 9× bracket in §2 exists precisely because this is unmeasured.
- The actual `IDRIVE` register value is firmware-defined (`DRV8353SRTAR`, SPI
  variant), not a board resistor, so the driver current cannot be read off the
  schematic. It has to come from the firmware.
- `θ_sink` values are `1/(h·A)` for a flat plate at the stated h. A real finned
  extrusion and a real fan curve will differ; the ordering of options is more
  trustworthy than their absolute values.
- Whether 400–450 A is a valid requirement is the user's call. The repo
  specified 360 A.
- The DRC state of all three boards is disqualifying regardless of thermals. Each
  row below was re-run this pass from an isolated copy, in the folder that holds
  the board, with `kicad-cli 9.0.7 pcb drc --severity-all --format json --units mm`:

  | board | scored against | violations | unconnected |
  |---|---|---|---|
  | `esc` (`hardware/esc/esc/esc.kicad_pcb`) | its own `.kicad_pro` | 382 | 282 |
  | `esc_rev_b` (`hardware/esc/rev_b/esc_rev_b.kicad_pcb`) | its own `.kicad_pro` | 738 | 499 |
  | revc8 (`esc-power-eng/drc/REVC_s203/board.kicad_pcb`) | its own `.kicad_pro` + `.kicad_dru` | **575** | 166 |

  **The revc8 figure in the first draft of this document was wrong, and wrong in a
  way that flattered the board.** It said 278. That number is real, but it is the
  *bare-file* score: a `.kicad_pcb` with no `.kicad_pro` and no `.kicad_dru` beside
  it is graded against KiCad's defaults, not against the 0.250 mm 4 oz rule set
  this board was designed to. Measured on the same board file:

  | files present | violations | unconnected |
  |---|---|---|
  | bare board only | 278 | 166 |
  | board + `.kicad_pro` | 946 or 947, run-dependent | 166 |
  | board + `.kicad_pro` + `.kicad_dru` | **575** | 166 |

  The middle row is a range, not laziness. `kicad-cli` is not deterministic at
  count level here: five consecutive runs of the identical bytes gave
  947, 947, 947, 947, 946, and the difference sits entirely in `clearance`
  (468/469/470). The bare and full-rule counts were stable 5-of-5. This is KiCad's
  known row-identity instability -- the same physical defect can be reported once
  or dropped when KiCad picks which representative object to name -- surfacing at
  count level instead of only inside the row text. Quoting `946` or `947` as *the*
  number would be false precision, so the table says so.

  So the 278/166 pair that other ESC reports quote for this board reproduces
  exactly -- as the bare-file number. `REPORT.md:1986` had already warned that "the
  575/167 baseline quoted in earlier passes does not reproduce"; it was right that
  575 appears, and 575 is what the record rule set returns. The revision judgement
  does not change: all three boards are disqualified either way, and revc8 is still
  the best of the three on violations even at 575. What changes is that the number
  here is now the one its own rule set produces, on the same standard applied to
  the other two.

  The other two rows needed no correction. Both reproduce their quoted counts
  exactly when scored with their own `.kicad_pro`, and neither board has a
  `.kicad_dru`.

  None of the three is fabricable as it stands, so "closest to 400 A" is a relative
  statement about thermal headroom, not a shipping recommendation.

---

## 9. Provenance of every number

| claim | produced by |
|---|---|
| band mapping, I_dev factor | `build/doc_numbers.py`, `build/deriv_i_dev.py` |
| all Tj, ceilings, θ_sink requirements | `build/doc_numbers.py` |
| switching-loss bracket | `build/sw_bracket2.py` (gated, 6 controls) |
| shared-sink model, TIM | `build/sink_network.py` (3-way proof) |
| R_DS(on) knots, k(Tj) | `work/curves/rds_curve.csv`, 47 vector-point rows |
| θ_JA area rule | `work/revc8/scripts/fet_thermal.py:40-52` |
| Qg/Qgs/Qgd/Qsw/Qoss, tr/tf, RthJC | datasheet `work/curves/ds/try1.pdf` pp. 3–4 |
| IDRIVE is a current source | ti.com/product/DRV8353 feature list |
| Vbus, f_sw, 360 A spec | `docs/hardware/REV_B_ARCHITECTURE.md:16,18,21` |
| Ta = 40 °C, forced air mandatory | `esc-power-eng/REPORT.md` §14.6 |
| copper area per phase node | text parse of each `.kicad_pcb` |
| FET courtyard 156.9 mm² | `fp_rect` on `F.CrtYd`, 10.60 × 14.80 mm |
| DRC counts | `kicad-cli 9.0.7 pcb drc`, isolated copy per board |
| **every figure above, re-derived** | **`tools/hardware/audit_esc_current_ceiling.py`** |

The audit lives in this repository, next to the document it checks. It parses
this file, extracts each quoted value from it, and re-derives it with a different
algorithm — bisection on the residual rather than the model's fixed-point
iteration, closed form where the curve is linear — across **192 checks**. It exits
0 only if every figure reproduces, and it asserts a row count for each table, so
a table that stops parsing fails loudly instead of comparing zero rows and
reporting success.

`tests/test_esc_current_ceiling.py` runs it under `pytest tests`, so a stale
figure fails the suite like any other regression. That test also holds an
inventory of every table in this document: each one is either gated or listed as
a deliberate exemption with its reason, so a new table cannot appear here
unverified.

Regression control: single-cell mutations across all seven gated tables fail the
audit and name the cell. That is how the `96.8 %` rounding error and a mutated
frequency row were caught before this document was committed — the first version
of the audit compared the model against numbers typed into itself, which is a
mirror, not a check.

Scripts that are not part of the shipped verification (the exploration that
produced these numbers) remain in `D:\CodeProjects\edf-esc\build\`. Two superseded artifacts are worth knowing about so they are not mistaken for
current results. `build/sw_bracket.py` computed the wrong loss-window charge (its
helper added `Qgs` to its own argument, so a row labelled 34 nC actually used
87 ns); it is superseded by `build/sw_bracket2.py`. `build/verify_structure.py`
once printed a 415 A `esc_esc` ceiling from an RC edge model; it has been
rewritten to the bracket and now names 415 A and 534 A as retracted so they
cannot be resurrected from its output.