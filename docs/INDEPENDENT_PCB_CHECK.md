# Independent board-file check

**Hold. Documentation only. No board changes or sign-off.**

Fresh KiCad CLI 10.0.8 checks at `0ae0f27fb92719c4caad959f0f5ec486cf485266`, using each checked-in PCB and same-stem project, all severities. This is a fabrication-rule check, not an operational or flight test.

| Exact board | Errors | Warnings | Unconnected items |
| --- | ---: | ---: | ---: |
| `hardware/main/main.kicad_pcb` | 98 | 104 | 0 |
| `boards/esc-console/r49_4mil.kicad_pcb` | 0 | 5 | 68 |
| `boards/esc-power/revc8_r6_4mil.kicad_pcb` | 0 | 48 | 47 |

The current main-board check reports 17 shorting-rule findings; the older README total of 38 should not be treated as this tool's result. The ESC warning rows are footprint-library warnings; their unconnected items are a separate blocking count. No design change or improvement was observed by running a different checker/version.

SHA-256 in table order:
- `f4e7d13ac59df0c73ca3f3472165f8f32c1672cf19fa0a5fd1a8a1064b81ca0c`
- `2e2a29c5e94b060f5128c9f47ff60e46a50a2c693273ca1883151449472ba0e1`
- `4efdd80ab741cf767e6a682e0b64f9e7edfb6fc8590370eae04763cc2661bc6e`

These findings do not verify schematic parity, functionality, or any fabrication package.

## ESC follow-up: why neither open count changed

- Fresh native KiCad zone refill on copies with their same-stem projects: console **68 → 68**, power **47 → 47** unconnected. Warnings stayed 5 and 48 respectively. No copper, rules, or net assignments were changed in the repository.
- Exported candidate netlists from both checked-in ESC roots, then compared actual numbered pad identities and grouping. Neither is a release match. Best console overlap is 40 of 727 netted layout pads against `hardware/esc/rev_b/esc_rev_b.kicad_sch` (only 24 of those 40 preserve connectivity grouping); neither root matched the power layout's 612 netted pad identities. This rules out treating either assembly as a verified match to those chassis projects.
- `peer/esc-console-result` and `peer/esc-power-result` are result placeholders, not completed routed boards. Do not inherit a claimed pass from them.

The next needed input is the authoritative schematic/netlist for these exact layout variants or a documented reference and pin mapping. Do not rename nets, suppress the open check, or use a guessed mapping to zero the report.
