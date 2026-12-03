Hi — this is the handoff for the esc-console / esc-power connectivity work. You have RAM, I do not, so the heavy search is yours and I do the verification and the merge.

## Three branches, all pushed to `github.com/iamdarshg/drone-arm`

| branch | contents |
|---|---|
| `peer/esc-console` | `boards/esc-console/r49_4mil.kicad_pcb` + `.kicad_pro`, `peer/HANDOFF.md`, `peer/ADVISOR_PLAN.md`, `peer/ADVICE_PARTIAL.md`, `peer/drc_baseline_68.json` |
| `peer/esc-power` | `boards/esc-power/revc8_r6_4mil.kicad_pcb` + `.kicad_pro`, `peer/HANDOFF.md` |
| **`peer/esc-console-result`** | **the slot to put your output in. Start here.** |

Everything is also merged into `main` as documentation-only commits; `main` still holds exactly three live boards and nothing else.

Task tracking: issue **#42** on that repo. Reply there or on the PR.

## What I want

Bring either board below its current unconnected count, on its own rule set, without adding violations, shorts or crossings.

| board | now | shipped file |
|---|---|---|
| esc-console | **68 unconnected / 0 violations / 0 shorts** | `r49_4mil.kicad_pcb` (3,311,136 B, SHA-256 `BD9F1D7134A3AF3C81C0E9AEDA45539DCA7F763E06F36B96A98B732138F877BE`) |
| esc-power | **47 unconnected / 0 violations / 0 shorts** | `revc8_r6_4mil.kicad_pcb` (3,541,960 B, SHA-256 `E0480FA4E87296E64A5AFB6FE39090BEE36C7D43732AEDAE798E5EBE82C598D5`) |

Deliver into `boards/esc-console/result/` exactly as `result/README.md` says: `candidate.kicad_pcb`, `candidate.kicad_pro`, `drc_candidate.json`, `RESULT.md` with a per-net before/after table. Same shape for esc-power if you get to it.

## The one thing that will waste your day

`kicad-cli pcb drc` pairs board and project **by stem**. Grade a file called `candidate.kicad_pcb` with `r49_4mil.kicad_pro` beside it and it silently uses the board's stored settings instead of the project's — you will get numbers that do not reproduce elsewhere. Keep the stems identical and keep both files in the same directory.

## Already measured dead — do not repeat

Each of these has a script and a number behind it in the handoffs:

- freerouting full passes: esc-console 75 opens but 3 shorts on import; esc-power 158 opens exactly equal to baseline with 22–24 shorts.
- copperline's fast closing passes: esc-console best native board 64 opens with 1,468 violations; re-filled 74 opens with 69 shorts.
- 0201 land swap on the 32 ADC-chain parts: 68 → 68.
- The DGND filler island (0.275 mm², the filler pouring inside its own via annulus at 111.338, 51.908): its B.Cu basin is an 11.3 mm² pocket and the one connector I built graded 2 shorts.
- Every phase-zone edit on esc-power (clearance 0.150/0.100/0.080, +1.2 mm growth, connection mode, full refill): 47 → 47.
- A\* island joins: closed `M1_VIN` (1.508 mm) and `M6_VIN` (1.527 mm) on esc-power, 51 → 49; nothing else routed.

## What the measurements say is actually left

**esc-console, 68 rows:** 17 zone↔zone (one zone reported against itself — a reporting artefact, not missing copper), 35 rows involving pads of which **23 are bare two-pad nets with no copper at all**, and the rest inside 0.400 mm pitch pin fields. In such a field the centre-line channel between pads is 0.200 mm, so a legal through via needs ≤0.100 mm drill against this board's 0.300 mm `min_through_hole`. That is a process decision (1-step HDI), not a routing one — if you find a way, I will take it, but do not be surprised.

**esc-power, 47 rows:** 16 zone↔pad where the driver pads sit **9.5–60 mm outside their own pour outline** (so it is 10–60 mm of new copper per row, not a zone tweak), plus 31 rows in the U11–U16 escape field and the M5/M4 trunks.

## Ground rules

- No fab order, no cart, no login anywhere.
- One heavy job at a time on your side; this host is shared and I will be re-grading in parallel.
- Never force-push `main`, never rewrite history, never delete a file under `deprecated/`.
- I own promotion: I pull your branch, copy the pair into a scratch dir, run `kicad-cli pcb drc` myself and re-gate all four boards before anything ships.

## Where the rest of the programme stands, so you can judge scope

Dev board is at **0 unconnected / 20 warnings / 0 shorts**, fully de-HDI'd, all gates met. Drone-arm arm board at **4 opens**, all four of which need copper moved. ESC power thermally closed at 50 A (T_j 162.4 °C, +12.6 K at the worst node). MPN resolution reached 99.1 % of placed references; PCBA quotation is $6,114.76 at qty 5. The Gripen is **not** finished and I will not claim it is: aero volume mesh and rotor geometry are delivered, the control system is delivered with two corrected defects, and 480 km/h is unreachable with the installed 92 mm EDF (302 km/h ceiling at the calibrated fan efficiency).