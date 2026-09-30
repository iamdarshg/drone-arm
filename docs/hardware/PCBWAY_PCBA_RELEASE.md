# PCBWay PCBA release preparation

**Current status: NOT READY TO ORDER.** The repository now has a guarded
PCBWay package generator, but neither Rev-B PCB has passed current routing and
DRC gates. Draft BOM/centroid files are quotation inputs only until the release
preflight says `READY_FOR_PCBWAY_UPLOAD`.

## Current board ceilings

The active layout limits are hard ceilings; a routing or BOM change must not
increase them:

| Board | Maximum outline | Current copper-layer target | Current release state |
|---|---:|---:|---|
| Flight control Rev-B | 140 × 100 mm | 4 | Fresh DRC on `main_rev_b_routed_clean.kicad_pcb`: 20 unrouted items, 129 violations (KiCad 9.0.7, 2026-09-29). |
| ESC Rev-B | 150 × 150 mm | 6 in the current root PCB | Fresh DRC on `esc_rev_b.kicad_pcb`: 499 unrouted items, 738 violations (KiCad 9.0.7, 2026-09-29). |

Fresh reports are saved as:

- `hardware/main/rev_b/reports/issue13_routed_clean_drc_20260929.json`
- `hardware/esc/rev_b/reports/issue13_root_drc_20260929.json`

Do not use the 165 × 165 mm or 170 × 160 mm ESC experiment packages. The
current ESC sources also have a stackup discrepancy: the architecture and
validation matrix describe four layers with 4 oz outer / 1.5 oz inner copper,
while the 150 mm root board is six layers with 4 oz outer / 2 oz inner copper.
The fabricator-quoted stackup must be reconciled before a PCBWay fabrication
package can be released. Do not reduce copper, creepage, clearances, thermal
paths, or current limits as a cost shortcut.

## PCBWay input files

PCBWay's current assembly instructions ask for:

1. **RS-274X Gerbers** for copper, solder mask, silkscreen, and solder-paste
   layers, from the same PCB revision being assembled.
2. **BOM in CSV or Excel** with quantity, reference designators, part number,
   description, package/assembly type, and manufacturer / manufacturer's part
   number for turn-key sourcing. PCBWay says ordinary resistors/capacitors may
   use value plus package when a part number is unavailable.
3. **Centroid / XY file** for populated SMT parts, with references matching the
   BOM and silkscreen/assembly drawings. THT parts are excluded from the SMT
   placement file.
4. **Assembly drawings / notes** for polarity, pin 1, DNP, through-hole work,
   unusual power hardware, special soldering, and test/programming requests.

Sources checked 2026-09-29:

- [PCBWay PCBA file requirements](https://www.pcbway.com/assembly-file-requirements.html)
- [PCBWay SMT ordering guide](https://www.pcbway.com/smt_ordering_guide.html)
- [PCBWay assembly service](https://www.pcbway.com/pcb-assembly.html)

## Guarded package workflow

`tools/hardware/pcbway_pcba_package.py` converts the repository's grouped BOM
into PCBWay's CSV fields and validates DRC, board-size audit, design-intent
audit, schematic-netlist references, component sourcing, and centroid/BOM
reference parity. Draft mode never generates Gerbers or a release ZIP. Release
mode emits Gerbers, separate plated/unplated drills, IPC-D-356, top/bottom SMT
centroids, reviewed assembly notes, a hash manifest, and a ZIP only after every
gate passes.

Example draft (run once per board, in a new output directory):

```powershell
python tools/hardware/pcbway_pcba_package.py `
  --board-name "Flight Control Rev-B" `
  --board hardware/main/rev_b/main_rev_b_routed_clean.kicad_pcb `
  --bom docs/hardware/REV_B_BOM.csv `
  --drc hardware/main/rev_b/reports/issue13_routed_clean_drc_20260929.json `
  --output .temp/pcbway/main-draft `
  --max-size-mm 140x100
```

For a release, also provide matching `--netlist`, `--positions`,
`--intent-audit`, `--layout-audit`, `--assembly-notes`, exact `--stackup`, and
an explicit `--layers` list, then add `--release`. A release attempt with any
missing evidence exits nonzero, writes a `RELEASE_BLOCKED` audit, and omits
Gerbers and the ZIP. Use separate new output directories; the script refuses
to overwrite non-empty output.

The grouped BOM is not yet sufficient for turn-key procurement: the current
source contains placeholder/generic MPNs, and several connector / custom power
hardware rows need explicit sourcing and assembly disposition. Resolve those
against PCBWay's actual in-stock catalog/quote rather than substituting parts
from value text alone. Keep DNP references explicitly marked and out of the
centroid export.

## Cost-down priorities that preserve electrical intent

1. Keep the board outlines at or below the limits above; compare any placement
   compaction against the same netlist, clearances, thermal paths, RF and
   high-current rules.
2. Minimize unnecessary PCB area and panel waste without enlarging the board.
   Ask PCBWay for matched quotes at the intended prototype quantity and quote
   both separate-board and panelized assembly; do not assume an advertised
   minimum order price applies to these large, thick-copper designs.
3. Use common, in-stock passive values/footprints where the electrical
   tolerance, voltage, dielectric, temperature, and power requirements are
   already specified. Keep high-current shunts, gate parts, safety clamps,
   bypassing, RF matching, and isolation components on their qualified exact
   MPNs.
4. Identify components that are better customer-consigned or installed after
   SMT (custom M5 lugs, large can capacitors, and any nonstandard heat-spreader
   hardware) and quote the assembly split. Do not represent a custom mechanical
   pad as a normal pick-and-place part.
5. Reduce layer count or copper weight only after full re-placement, routing,
   current/thermal analysis, impedance review, and DRC prove the alternative.
   The present six-layer ESC is not automatically interchangeable with the
   older four-layer documentation.
6. Keep actuator power external to the flight-controller logic supply unless
   a selected actuator set's simultaneous stall-current budget proves the
   rail, fuse, connector, and return path adequate. A lower-cost rail is not a
   substitute for verified worst-case current.

There is no reliable PCBWay price comparison in the repository yet. A quote
requires a frozen outline/stackup and a sourcing-resolved BOM; the vendor's
price calculator is not a substitute for that quote.
