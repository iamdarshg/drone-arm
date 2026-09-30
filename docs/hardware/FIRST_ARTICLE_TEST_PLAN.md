# Rev-B first-article qualification plan

**Status: procedure framework prepared; every physical test is NOT RUN.** No
identified final PCBA, firmware hash, motor fixture, or signed instrument log is
present, and the current PCB candidates fail DRC. This plan is not a completed
qualification record or permission to energize a board.

## Test record identity and archive

For every execution, identify the main-board and ESC PCB SHA-256, schematic
revision, BOM, stackup/lot, firmware hash, motor/actuator and fixture revision,
operator, reviewer, date, ambient conditions, instrument model/serial/calibration
date, firmware configuration readback, and raw-file hashes. Store files under
`hardware/validation/first_article/<board-revision>/<test-id>/` with:

- `procedure-run.md` (operator steps, limits, actual readings, disposition,
  signature/review);
- native scope/logic-analyzer or instrument files, not plots alone;
- instrument setup exports, photographs, scripts and processed CSV; and
- `SHA256SUMS.txt` generated after review.

Record status as `NOT RUN`, `BLOCKED`, `PASS`, or `FAIL`; never convert missing
data into a pass.

## Entry gates

| Gate | Required before any powered test | Current status |
|---|---|---|
| G0 | Board issue closed to a single exact schematic/PCB/netlist/BOM hash; fresh ERC/DRC with zero open items and no unresolved violations | **BLOCKED** — both current boards fail DRC |
| G1 | Fabricator stackup, copper weights, finished thickness, impedance, fuse/load assumptions and assembly lot identified | **BLOCKED** — ESC stack documentation conflicts |
| G2 | Firmware hash, watchdog/break behavior, motor/servo commands, safe outputs and configuration readback reviewed | **BLOCKED** — no identified release firmware/actuators |
| G3 | Test-specific numeric setup and abort limits reviewed by the responsible electrical/mechanical engineer; guarding and emergency disconnects installed | **BLOCKED** — no fixture or signed limits |
| G4 | Low-energy tests signed before applying higher voltage/current; each stage explicitly authorizes the next stage | **NOT STARTED** |

## Ordered test procedures

| ID / status | Equipment and setup | Operator steps | Pass criteria / abort | Archive |
|---|---|---|---|---|
| T00 Incoming inspection — NOT RUN | Calibrated calipers, microscope, DMM, build traveler | Verify board/lot hashes, outline, layer/stackup paperwork, connector and component orientation, solder/void defects, mounting/heat-spreader isolation, and serial/lot labels. Capture front/back photos. | **Pass:** exact release files and assembly lot match; no damage, polarity/orientation, assembly, or isolation discrepancy. **Abort:** mismatch or unknown part/substitution. | Photos, caliper log, BOM/MPN substitutions, AOI/X-ray (where required) |
| T01 Unpowered inspection and isolation — NOT RUN | DMM/4-wire ohmmeter, isolation tester only at an approved voltage | Check each battery input, motor return domain, logic ground, actuator rail, and chassis according to the approved net/isolation map. Record resistance versus time to identify capacitor charging; check polarity and resistance to ground on every rail. | **Pass limits:** exact netlist-derived limits must be signed in the run sheet before measurement; none are yet in the repo. **Abort:** unexpected low-resistance path, BATN-domain join, rail-to-rail short, insulation damage. | Raw resistance table, insulation-test setup/voltage, netlist/hash |
| T02 Flight-control logic-only bring-up — NOT RUN | Programmable bench supply, current probe, DMM, scope; actuator output-enable held inactive | With no motors/actuators attached, apply the reviewed logic-input voltage in current-limited steps. Verify MCU boot, clocks, reset, watchdog, sensor IDs, GNSS rail, CAN transceiver, and all outputs remain at safe inactive levels. Capture startup and rail transients. | Input must never exceed the documented source/board maximum. Current limit and rail tolerances are **BLOCKED pending exact board load/supply and datasheet corner review**. **Abort:** unexpected output enable, oscillation, overcurrent, rail out-of-range, reset loop or thermal rise. | Supply log, rail CSV, boot/CAN logs, output captures |
| T03 ESC auxiliary-only bring-up — NOT RUN | Current-limited programmable supply, isolated probes, electronic load | Keep every motor arm gate low and motor connectors open. Start at the reviewed low-voltage test point; verify internal and exported 5 V rails, current sharing, PTC/fuse behavior, startup, load step, and independent rail-short isolation. Do not connect servos until the actuator rail budget is signed. | Battery input ≤50.4 V maximum charged 12S. Rail voltage/current limits must match the exact LM5164 configuration and approved loads; current docs describe 1 A rails and a 0.75 A exported PTC. **Abort:** fuse/PTC heating, output outside tolerance, unintended arm, or coupled rail collapse. | Input/output rail waveforms, load-step trace, thermals, current limit settings |
| T04 MCU/driver configuration and safe arm — NOT RUN | SWD programmer, SPI logger, DMM, scope | Read back each DRV8353S register before arm. Verify 6× PWM mode, bidirectional CSA reference, 20 V/V CSA gain, required fault flags, conservative drive/dead-time/VDS setup, and clean fault registers. Exercise reset, watchdog, command timeout, and local/central arm interlock with power stage disabled. | Must match the reviewed register image byte-for-byte; all fault/break paths produce gate-off. Numeric dead-time and timeout values remain **TBD** in firmware and therefore block test entry. **Abort:** any gate output while disarmed or mismatched readback. | Register dumps, reset/watchdog/break logic traces, firmware hash |
| T05 PWM dead-time and break — NOT RUN | Isolated low-voltage gate-driver fixture, differential probes, ≥500 MHz oscilloscope | With the power bus limited to a reviewed low energy, capture all six complementary gate pairs across duty/frequency/temperature corners. Inject DRV `nFAULT`, external break, watchdog and command loss; measure gate-off latency and output overlap. | No high/low overlap; measured dead-time must exceed the selected MOSFET/driver minimum and satisfy loss/thermal limit. Exact reviewed values are **TBD**, so the test is blocked until recorded. **Abort:** overlap, false enable, or break path failure. | Raw gate waveforms, thresholds, register image, timing analysis |
| T06 Double-pulse / switching overshoot — NOT RUN | Guarded double-pulse fixture, isolated differential probes, current probe, high-bandwidth scope, reviewed DC-link fixture | Test one phase leg at staged current/voltage/temperature; repeat worst device/loop and tolerance points. Record VDS/VGS, ringing, current, switching energy, and gate behavior. Increase stress only after review of prior stage. | IPTC014N10NM5 is 100 V rated; this plan uses **90 V peak VDS as an initial engineering ceiling** (10 V margin) pending a signed derating review. SM8S51A datasheet maximum clamp is 82.4 V; correlate actual clamp behavior. **Abort** at 90 V peak, gate overstress, avalanche/repetitive clamp, abnormal ringing or fixture limit. | Native waveforms, probe calibration/de-skew, device/fixture IDs, energy/loss calculations |
| T07 Current-sense calibration — NOT RUN | Calibrated current source/load, precision DMM, scope, firmware raw ADC capture | Inject zero and positive/negative current through each of three phase shunts and the bus shunt. Capture analog outputs and ADC samples at operating sample phases; test polarity, gain, offset, skew, common-mode disturbance, and fault limits. | Design basis: 0.5 mΩ shunts, 20 V/V, 10 mV/A, 60 A rated continuous point. Proposed bench acceptance is gain/linearity within ±2% over the reviewed operating range; final acceptance needs independent review. **Abort:** polarity error, saturation before the allowed current, excess skew or unsafe trip behavior. | Calibration points, raw ADC, traceable meter certificate, fit residuals |
| T08 Current-limited motor rotation — NOT RUN | Guarded motor fixture, dynamometer/torque sensor, tachometer, programmable battery emulator, emergency disconnect | Attach one motor cell, verify phases, sensor direction, rotor lock, gate-off, current limit and communication. Begin unloaded at reduced voltage/current; verify encoderless position estimation/FOC before load. Raise one stage at a time. | No run until selected FA4119 motor/propeller, restraint and overspeed limit are reviewed. Current design continuous point is 60 A per channel; do not exceed. The documented initial mechanical RPM limit is 13,000 RPM. **Abort:** loss of command, unexpected current, vibration, overspeed, desync, motor/ESC temperature limit. | Motor/prop serial, RPM/current/torque logs, scope traces, video, fixture record |
| T09 Thermal and motor-temperature protection — NOT RUN | Calibrated temperature sources, thermocouples, IR reference, guarded dyno, production heat spreader/airflow | Verify all six ESC-board NTCs independently. After motor sensors are designed and installed, test winding and bell sensors per channel using calibrated temperature sources and guarded motor heating; inject open, short, stale, swapped and implausible values. | Motor targets: winding rollback 100–110 °C, shutdown at 120 °C; bell/magnet warning 70 °C, shutdown at 80 °C. A missing/invalid reading inhibits arming or commands the specified conservative state. ESC-board NTC is not accepted as motor-temperature proof. **Abort:** uncommanded power, sensor non-monotonicity, thermal runaway, or limit crossing without response. | Per-channel calibration, raw traces, injection logs, placement photos, thermal soak data |
| T10 Regeneration and bus disconnect — NOT RUN | Battery emulator capable of source/sink, energy-absorbing load, isolated voltage/current probes, guarded dyno | At reduced energy, decelerate motor and record DC-link voltage, battery return current, gate state and clamp temperature. Repeat with allowed battery charge current reduced and with controlled bus disconnect. | Board TVS is a pulse clamp, not a sustained dump load. Test must remain below reviewed MOSFET/TVS/battery limits; regenerative energy and charge-current boundaries remain **BLOCKED** until selected battery and current limits are recorded. **Abort:** bus overvoltage, clamp heating, uncontrolled gate state or battery charge-limit violation. | Energy balance, battery/emulator config, bus waveform, TVS thermal traces |
| T11 Fault, CAN-FD and degraded control — NOT RUN | CAN-FD fault injector, isolated scope, motor/servo hardware in guarded fixture | Inject command timeout, bus-off, CRC/error storm, watchdog reset, locked rotor, phase-open/short in rated fixtures, one servo jam, actuator rail brownout, and single-branch short. Verify isolation, fault reporting, timeout, retry and unaffected channels. | Flight interface targets: ≥400 Hz command updates, ≤10 ms command-to-actuator latency, ≥200 Hz feedback, stale detection by 20 ms. Fail-safe state and recovery policy must be specified for the exact controller. **Abort:** unintended arm/output, more than one branch lost from a single fault, no fault indication, or violated timing. | CAN trace, per-channel output/feedback waveforms, fault matrix, firmware hash |
| T12 RF/GNSS coexistence — NOT RUN | VNA, spectrum analyzer, RF power meter, GNSS simulator/attenuator, 915 MHz test setup, motors/ESC in guarded fixture | Verify antenna/feed/match first; measure conducted spectrum and GNSS C/N0/fix/velocity under staged motor switching, CAN activity, radio TX and rail loads. Sweep motor/electrical frequency and load. | Exact 915 MHz output/EIRP and GNSS sensitivity/coexistence limits must be entered from the radio configuration, receiver requirements, and regional rules before test; presently **BLOCKED**. **Abort:** regulatory limit, RF damage, GNSS loss outside requirement, or unsafe RF fixture condition. | VNA Touchstone, spectrum files, GNSS raw logs, duty/power settings, photos |

## Current blockers

- Neither board is presently a fabrication candidate (see `RELEASE_STATUS.md`).
- The motor-winding/bell sensor circuit and installation method are not yet
  present on the ESC design.
- The current ESC user-reported 5 V actuator-power capability conflicts with
  the documented 1 A buck / 0.75 A fused export. See
  `ACTUATOR_IO_720KPH.md` for the required current-budget reconciliation and
  optional 6 V buck constraint.
- The actuator MPNs, physical power rail, servo timing/jitter and feedback
  sensor interface are not frozen.
- No physical test has been executed or archived; all rows above remain
  `NOT RUN` until the entry gates and review signatures are satisfied.
