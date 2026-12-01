# Drone Arm

Flight-controller arm board plus its ESC console and ESC power stage. Three boards are current here; that is the permitted exception, every other repository in this programme carries exactly one.

## Boards of record

| board | file | opens | violations | shorts | crossings | vias | finish |
|---|---|---|---|---|---|---|---|
| `esc-console` | `boards/esc-console/r49_4mil.kicad_pcb` | 68 | 0 | 0 | 0 | 340 | ENIG |
| `esc-power` | `boards/esc-power/revc8_r6_4mil.kicad_pcb` | 47 | 0 | 0 | 0 | 295 | ENIG |

These are the only boards in this repository that are current. Everything else is under `deprecated/` with a note naming what replaced it, kept for provenance and not to be fabricated.

## The defect that blocks ordering

Each layout carries footprints whose pads have **no `(net ...)` clause at all** - not a net of zero, an absent clause. A pad outside every net is invisible to connectivity checking, so a board can report `opens: 0` while a part is wired to nothing. Measured on these boards:

| board | footprints | pads | un-netted pads | entirely un-netted footprints |
|---|---|---|---|---|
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
hardware/main/       the arm board (main.kicad_pcb), unchanged path
boards/esc-console/  ESC console, 107.1 x 60.1 mm, 4 copper layers
boards/esc-power/    ESC power stage, 151.87 x 122.65 mm, 4 copper layers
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
