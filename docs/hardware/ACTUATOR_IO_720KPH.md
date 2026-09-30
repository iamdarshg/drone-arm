# Flight-control actuator I/O and power contract

**Status: interface proposal; actuator MPNs and board routing are not frozen.**
Keep the flight-control PCB at or below 140 × 100 mm. The baseline aircraft
needs six independent airframe actuators (two elevons and four vector vanes),
while the expanded interface request is up to twelve PWM servo/standard-ESC
command channels and more if a later design requires them. The custom six-motor
ESC remains on CAN-FD.

## Current resources

The main Rev-B schematic now has seven PWM nets and connectors:

- J60–J66, PWM_ESC1–PWM_ESC7 on RP2354B GPIO34–GPIO39 plus GPIO40/ADC0 (pad 49)
  for the seventh channel;
- each 1×03 connector is documented as pin 1 `CAN_5V` (+5 V logic rail),
  pin 2 PWM, pin 3 `CAN_GND`, matching the compact-board PWM header rework;
- RP2354B schematic symbol pins GPIO41–GPIO47 are marked ADC1–ADC7 and remain
  unallocated; GPIO40/ADC0 is now committed to PWM_ESC7. Remaining spare pins
  must still be confirmed against the exact RP2354B package pin table before
  assignment; and
- the custom ESC command/telemetry path remains CAN-FD.

Note: on RP2350/RP2354B the hardware PWM slices cover GPIO0–GPIO29 only, so the
seven actuator outputs are driven from PIO/DMA (or the RP2350B PWM-capable pins
if the footprint is re-mapped). GPIO34–GPIO40 are PIO-capable; the firmware
timing budget in the "Extension to twelve command channels" section applies.

For the six required feedback-equipped actuators, the area-minimal candidate is
to retain J60–J65 and PWM GPIO34–GPIO39, repurpose each connector's current
CAN_5V contact as one analog position-feedback signal, and allocate six audited
ADC pins for those signals. This requires a schematic/PCB/netlist revision,
input protection/filtering, and an actuator feedback range compatible with
the selected MCU ADC. It is not a current board connection and has not been
physically tested.

## Extension to twelve command channels

The MCU symbol exposes GPIO41–GPIO47 in addition to the seven current PWM pins
(GPIO34–GPIO40), so there are at most fourteen candidate pins in the immediate
34–47 range. That is a pin-count opportunity, not a confirmed channel
allocation. Before claiming twelve simultaneous outputs:

1. verify each pin's PWM/PIO alternate-function mapping, reset state, drive
   strength, and conflict with ADC, boot, debug, and board signals in the
   exact RP2354B data sheet and netlist;
2. implement all timing with hardware PWM or a bounded PIO/DMA design; no
   software bit-banging in the flight-control loop;
3. prove that all channels update coherently at ≥400 Hz, meet ≤10 ms
   command-to-output latency, and maintain electrical pulse width/rate/jitter
   at connector pins under worst-case CPU, CAN-FD, GNSS, and logging load;
4. provide a hardware output-enable/reset gate with fail-safe inactive level,
   watchdog and command-age enforcement, and independent single-channel
   isolation; and
5. preserve the six custom-ESC CAN-FD control/telemetry channels and expose
   channel identity, mode, update age, output state, and fault status.

If twelve independent position-feedback streams are also required, twelve
output pins alone do not satisfy the interface. GPIO46–GPIO47 are the only two
pins left in this tentative 34–47 expansion after assigning GPIO34–GPIO45 to
twelve outputs (GPIO34–GPIO40 are the seven committed channels). The next design should compare a low-cost analog multiplexer
plus MCU ADC against a multi-channel external ADC, including conversion rate,
settling, fault isolation, serial-bus contention, and cost. Do not use a
general-purpose I/O expander or software serial PWM as the timing source for
flight-critical actuator outputs.

## Connector and signal requirements

Freeze each actuator channel with:

- command protocol and pulse endpoints/rate, logic level, edge polarity,
  refresh deadline, startup state, and timeout state;
- feedback sensor type, 0–3.3 V or digital range, calibration, freshness
  threshold, jam/stale detection, and independent channel identity;
- signal-return pin referenced to flight-controller logic ground, kept separate
  from the ESC's six high-current BATN motor-return domains;
- connector part number, keying, pitch, mating harness, pin-1 mark, and
  assembly/inspection drawing; and
- a per-channel short/open isolation test and safe output result.

The actuator supply must not use a flight-controller or ESC logic rail until
the exact selected actuator's simultaneous stall-current budget, fuse,
connector, and conductor limits demonstrate margin.

## Power-budget reconciliation

There is a source-file discrepancy to resolve before allocating servo power.
The user reports that the ESC has a strong 5 V buck available. The current
`REV_B_ARCHITECTURE.md` instead describes two LM5164 1 A rails, with the
flight-board-export rail fused; the BOM identifies F701 as a 0.75 A PTC. These
documented limits do not establish capacity for six or twelve servo stall
currents. Verify the exact schematic net, current limit, fuse, connector rating,
thermal environment, and load transient at the as-built board before using it.

For a selected actuator set, budget the worst credible simultaneous load as
`I_peak = sum(I_stall_i)` for the channels that can stall together, then include
startup/acceleration transients and regulator/thermal derating. Size each
branch so a single actuator short does not collapse the rest of the actuator
rail or flight-control logic. Keep actuator return-current loops out of the
IMU, GNSS, RF, and CAN reference paths.

A 6 V buck is an option only if the source feeding it is above 6 V across the
full operating envelope. It cannot be bucked from the documented 5 V rail;
it would need a suitable upstream/raw battery source and 12S input/transient
rating, or else a boost/buck-boost topology. Price and qualify either option
only after the actuator voltage and stall current are selected.

## Cost and PCB-area plan

- Reuse six existing command connectors and MCU pins for the first six
  actuators; avoid a second MCU or external PWM IC unless pin/timing analysis
  proves the integrated hardware insufficient.
- Keep servo/motor power off the signal PCB routes; supply it through an
  appropriately rated external harness or separately protected converter.
- For a twelve-output build, first see whether six additional output nets and a
  compact connector fit by repacking within the existing outline. Do not add
  another PCB or increase outline until compact routing, connector access, and
  serviceability have been measured.
- Treat a single high-density harness connector as a quote option against
  individual connectors; retain enough returns and separation for signal
  integrity and serviceability.
- Keep the existing CAN-FD custom-ESC path; do not consume its bus pins or
  repurpose its local motor-return references for standard servos.

## Bench acceptance

Use the exact production actuator, harness, converter, and board revision.
Capture all command pins simultaneously at maximum channel count while
measuring update jitter, output-enable behavior, and latency. Read all feedback
channels at ≥200 Hz with freshness detection at 20 ms. Inject command loss,
watchdog reset, actuator open/short, jam, rail brownout, and one-channel short;
verify that other channels and CAN-FD remain operational and that the defined
degraded allocation is deterministic. Record raw logic-analyzer/oscilloscope
files and rail-current/voltage traces.

Reference issue: [#18 — six high-speed airframe actuator interfaces and
feedback](https://github.com/iamdarshg/drone-arm/issues/18).
