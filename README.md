# Drone Arm

Flight-controller arm board plus its ESC console and ESC power stage. Three boards are current here; that is the permitted exception for this programme.

## Boards of record

| board | file | opens | violations | shorts | crossings | vias | finish |
|---|---|---|---|---|---|---|---|
| `main` | `hardware/main/main.kicad_pcb` | 0 | 103 | 38 | 0 | 281 | ENIG |
| `esc-console` | `boards/esc-console/r49_4mil.kicad_pcb` | 68 | 0 | 0 | 0 | 340 | ENIG |
| `esc-power` | `boards/esc-power/revc8_r6_4mil.kicad_pcb` | 47 | 0 | 0 | 0 | 295 | ENIG |

These are the only boards in this repository that are current. Everything else is under `deprecated/` with a note naming what replaced it, kept for provenance and not to be fabricated.

## Revision status

Current revisions: `hardware/main/main.kicad_pcb` (arm board),
`boards/esc-console/r49_4mil.kicad_pcb` and `boards/esc-power/revc8_r6_4mil.kicad_pcb`.
The main and ESC boards entered this repository's present location at commit `4afc195`
(2026-12-01).

The 18 earlier layouts still present in this repository are:

> **DEPRECATED — historical reference only; do not fabricate.**

They were moved unchanged, so their bytes and history are intact.

Every fabrication and assembly instruction in this README points at the current revisions
and nothing else: the Gerbers, drill files, job files, position files, BOM and CPL beside
each board of record. There are no obsolete variants in any default release path, and no
tags exist in this repository, so the commit ids are the reference points. The full
per-variant table is in `deprecated/DEPRECATED.md`.



## The defect that blocks ordering

Each layout carries footprints whose pads have **no `(net ...)` clause at all** - not a net of zero, an absent clause. A pad outside every net is invisible to connectivity checking, so a board can report `opens: 0` while a part is wired to nothing. Measured on these boards:

| board | footprints | pads | un-netted pads | entirely un-netted footprints |
|---|---|---|---|---|
| `main` | 112 | 668 | 124 | 0 |
| `esc-console` | 169 | 861 | 131 | 2 |
| `esc-power` | 224 | 1680 | 564 | 51 |

The affected references are named in `PLACEHOLDERS.md` in each board directory. Resolving them needs the schematic this layout came from, so it is a human decision per pad; nothing is guessed here. Mounting holes, fiducials and test points are excluded because they are legitimately net-free.

## What each board directory holds

- `<stem>.kicad_pcb` and `<stem>.kicad_pro` - the design of record and its rules. `kicad-cli` pairs board and project **by stem**, so both must keep the same basename.
- `drc_<stem>.json` - the full `kicad-cli pcb drc --severity-all` output for that pair
- `GATE_<stem>.json` - opens, violations by type, shorts, crossings, via census, finish
- `PLACEHOLDERS.md` / `PLACEHOLDER_SUMMARY.json` - the un-netted-pad finding
- `fab/` - Gerbers, Excellon drill file, `.gbrjob`, and the KiCad position file
- `PCBWay_BOM.csv`, `PCBWay_CPL.csv`, `PCBA_NOTES.md` - assembly data

## Repository layout
```
hardware/main/       the arm board (main.kicad_pcb), its schematic and its libraries
boards/esc-console/  ESC console, 107.0 x 60.0 mm, 4 copper layers
boards/esc-power/    ESC power stage, 151.77 x 122.55 mm, 4 copper layers
deprecated/          nineteen earlier layouts, kept for provenance
README.md
```

## Reproducing the gate

```
"C:\Program Files\KiCad\9.0\bin\kicad-cli.exe" pcb drc \
  --format json --severity-all --units mm \
  --output <board-dir>/drc_<stem>.json <board-dir>/<stem>.kicad_pcb
```

`kicad-cli` reports an `--output` path but resolves the project from the board's basename, so a renamed copy silently falls back to the board's own stored rules.

## One defect worth naming

All 38 `shorting_items` rows on the arm board are a single footprint: `AE1`, the TI SWRA416 868/915 MHz antenna, has 20 pads and exactly one `(net ...)` clause between them, so its own pads and segments register as shorting each other. 37 of the 38 involve only netless items - not one row is a net-versus-net short. `AE1` also owns every one of the board's 124 un-netted pads, which is why the arm board reads 124 floating pads and still 0 opens.

