# Flight-control readiness for a 720 km/h design point

**Status: requirements assessment, not a flight-release design.** The current
Rev-B flight-control PCB is sized to remain at or below **140 × 100 mm**.
Nothing in this assessment authorizes a larger outline or a high-speed flight
test.

## What 720 km/h changes

720 km/h is 200 m/s. At standard sea-level density, the incompressible
dynamic-pressure estimate is

```text
q = 0.5 × rho × V² = 0.5 × 1.225 kg/m³ × (200 m/s)² ≈ 24.5 kPa
```

This is roughly Mach 0.58 at 15 °C at sea level; actual Mach and dynamic
pressure vary with altitude, temperature, and atmospheric state. Surface hinge
moments and structural loads scale with dynamic pressure and geometry. The
speed alone cannot determine the required gyro range, servo torque, control
bandwidth, or air-data range: those need the airframe geometry, inertia, mass,
centre-of-gravity envelope, control-surface authority, maximum angular rates,
altitude envelope, and structural load limits.

At 200 m/s, the vehicle translates 0.5 m during a 400 Hz update interval and
0.2 m during a 1 kHz interval. A 10 ms command-to-actuator delay corresponds
to 2 m of travel; 20 ms stale feedback corresponds to 4 m. These are timing
budgets, not claims that the current firmware or servos meet them.

## What is already on the main board

The current Rev-B BOM and schematic identify:

- one TDK/InvenSense **ICM-42688-P** IMU (U20), specified by TDK with gyro
  ranges through ±2000 °/s and accelerometer ranges through ±16 g;
- one ST **LSM6DSO32** IMU (U21), whose wider-range variant supports up to
  ±4000 °/s gyro and ±32 g accelerometer ranges;
- one **LPS22DF** absolute-pressure barometer (U22);
- one **Quectel LG77L** GNSS module (U30), a single receiver/antenna path;
- seven PWM outputs on RP2354B GPIO34–GPIO39 plus GPIO40/ADC0 (PWM_ESC7,
  connector J66); and
- seven schematic MCU pins GPIO41–GPIO47 marked ADC1–ADC7, available for an
  audited reassignment (GPIO40/ADC0 is now committed to PWM_ESC7).

The two IMUs provide useful range/noise diversity, but they share one PCB,
mechanical mount, and thermal/vibration environment. They do not by themselves
provide independent airspeed, angle-of-attack, sideslip, or navigation
redundancy. The LPS22DF is a static/absolute-pressure barometer, not a pitot
airspeed system. The GNSS receiver is for navigation/time; its position output
must not be the inner-loop attitude or rate sensor.

TDK publishes 2.8 mdps/√Hz gyro noise and the selectable full-scale ranges for
ICM-42688-P on its [product page](https://invensense.tdk.com/products/motion-tracking/6-axis/icm-42688-p/)
and [datasheet](https://invensense.tdk.com/en-us/download-resource/ds-000347-icm-42688-p-datasheet).
The ST [LSM6DSO32 data sheet](https://www.st.com/resource/en/datasheet/lsm6dso32.pdf)
is the source for its extended gyro/accelerometer ranges. The precise speed,
temperature, and vibration operating envelope still needs an airframe-level
requirements definition.

## Required sensing work

1. **Close the rate and acceleration envelope.** From the airframe model and
   flight-control analysis, define peak body rates, angular acceleration,
   translational acceleration, vibration spectra, and allowable saturation
   duration. Select sensor full-scale ranges with margin; test clipping,
   noise density, bias drift, latency, cross-axis sensitivity, and aliasing on
   the assembled board. Do not increase range solely because the aircraft is
   faster in straight flight.
2. **Keep high-rate attitude sensing local and deterministic.** Define an IMU
   sample/estimator/control schedule, hardware timestamps, FIFO/interrupt
   servicing, anti-alias filtering, motor/RF interference handling, and
   vibration-notch strategy. Test the mounted board across the motor RPM and
   control-surface vibration spectra. A target loop rate must be justified by
   the airframe dynamics, not by raw sensor ODR.
3. **Add air data for high-speed control.** Specify at least a pitot/differential
   pressure path plus static pressure, probe placement, overpressure range,
   temperature compensation, calibration, blockage/icing detection, update
   rate, and failover. Add angle-of-attack/sideslip sensing if the control law
   needs direct stall-margin or lateral-flow feedback. Define test points
   through 200 m/s and the maximum altitude/density corner, including
   compressibility and probe-position corrections. A single PCB barometer does
   not meet this need.
4. **Close navigation requirements.** Obtain the LG77L's configured update
   rate, dynamic model, velocity/acceleration limits, and timing behavior from
   its exact datasheet/firmware configuration. Compare those limits with the
   mission envelope. If heading or fault tolerance requires it, evaluate a
   second spatially separated GNSS antenna/receiver or a dual-antenna heading
   solution. GNSS loss must degrade navigation while the IMU/air-data inner
   loop remains local.
5. **Define independent fault checks.** Compare independent IMU channels,
   air-data sensors, GNSS velocity, and actuator feedback with freshness and
   plausibility limits. Specify deterministic degraded modes and disarm/fail
   behavior before assigning more sensors to pins.

## Board compression and sensor placement

The existing main-board candidates and DRC reports do not prove that the
140 × 100 mm area is fully packed or that it can be safely reduced. The current
`main_rev_b_routed_clean.kicad_pcb` still has 20 open items and 129 fresh DRC
violations; the main-board route audit additionally flags USB/CAN skew and RF
layer/via policy failures. A smaller outline is plausible only after:

- identifying mechanical keep-outs, connector/cable access, GNSS/RF antenna
  clearances, and IMU vibration/thermal placement constraints;
- removing dead copper/placement whitespace without moving sensor axes or
  breaking return paths and controlled-impedance corridors;
- routing the exact same netlist at or below 140 × 100 mm; and
- rerunning DRC, RF/differential-pair/sensor-noise audits, BOM/CAM, and physical
  fit checks.

The lowest-cost route is to reuse the two existing IMUs and the existing GNSS
until the envelope analysis demonstrates a measurable gap. Prioritize adding
the missing air-data interface and the required actuator interface using
existing MCU pins/connectors where possible; do not add expensive sensors
without a quantified requirement. Do not place new sensors into the already
crowded board until the compacted placement is routeable and audited.

## Acceptance evidence still required

- signed 720 km/h flight envelope and control-bandwidth analysis;
- chosen sensor/actuator MPNs with range, noise, update, latency, and temperature
  budgets;
- revised pin map, schematic/netlist, and firmware acquisition/fusion tests;
- vibration, air-data calibration, GNSS dynamic, actuator timing, and
  fault-injection results on identified hardware; and
- a fresh compact-board DRC/CAM/PCBA package within the stated outline limit.
