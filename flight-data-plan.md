# Flight data plan

The plan for the next black box: what it has to record for the micro and regular class planes,
how each quantity will be measured and computed, and the order of work toward the first
regular class flight test, around February 2027. **It is a plan, not a set of decisions.**
Each part gets a record in [`records/`](records/) when the team settles it, and is cut from here
once the record, the code or `tasks.md` holds it.

The approach does not change: the logger records raw sensor values and everything else —
calibration, fusion, smoothing — happens on the laptop afterwards
([Raw logging](records/raw-logging.md)).

## Required data

| Quantity | What it is | Source |
|---|---|---|
| Airspeed | | Pitot tube |
| Ground speed | | GPS |
| Flight path | | GPS |
| Orientation | Roll, pitch and yaw over time. | IMU, fused with GPS and magnetometer |
| IMU data | Three-axis acceleration and angular rate. | IMU |
| Battery voltage | | Power module, or a voltage divider ([Current and voltage](#current-and-voltage)) |
| Propulsion power | **Not yet defined.** Electrical power (voltage × current) is easy; shaft power needs RPM; thrust power needs thrust. Define it by the design decision it is for. | Current and voltage, at least |
| Physical stick position | Position of each stick axis before expo, rates or trim. | Transmitter logging (reportedly a setting) |
| Pilot command | Each processed channel command after expo, rates and trim and before gyro correction, aligned with the corresponding receiver output. | Transmitter logging, or a second receiver ([Controller data](#controller-data)) |
| Final output command | Throttle command and estimated commanded deflection for each servo, left and right ailerons separately. Mark when each servo command reaches either configured travel limit, and for how long. | Servo signal taps |
| Trim setting | Starting trim for each adjustable surface, and the time, direction and size of each change. | Transmitter logging |
| Rate setting and gyro mode | Active rate and gyro mode throughout the flight, with switch times marked. | Transmitter logging |

The transmitter is a Spektrum NX8 or NX10; the notes this plan came from name both.

## How the data is computed

### One estimator, run after the flight

Orientation, ground speed, flight path and in-flight airspeed all come from **one** estimator
rather than one algorithm per quantity. It tracks attitude, velocity, position, gyro and
accelerometer biases, wind and a pitot scale factor, from the IMU, GPS, pitot, barometer and
magnetometer.

It runs forward through the log as a Kalman filter, using PX4's EKF2 equations as the validated
reference, and then **backward** as a smoother, using the data after each moment as well as
before it. That backward pass is what post-processing gains over a real-time filter. Porting
EKF2 itself is not planned: it is large and built for real time; a smaller filter with the same
states is a few hundred lines of Python.

Every output is checked against something independent: GPS track direction, flight video, the
wind-tunnel table.

| Quantity | From the estimator |
|---|---|
| Orientation | The main payoff of fusion. Needs lever-arm compensation for every sensor not at the CG: the IMU's offset is already in each `cal_NNN.txt` (`r_imu_from_cg_cm`); measure the GPS antenna's and the pitot's the same way. Put the IMU as near the CG as possible. |
| Ground speed | GPS velocity is already accurate in steady flight. The estimator adds rate between GPS fixes and bridges dropouts; it does not add much accuracy. |
| Flight path | GPS position, smoothed by the estimator at no extra cost. Low priority: it is unlikely to change a design decision. |
| Airspeed | The pitot pipeline stays as it is ([Airspeed calibration](records/airspeed-calibration.md)). The estimator adds wind and a pitot scale factor, observable in turns — PX4's airspeed fusion is the reference — which checks the wind-tunnel table on every flight. The pitot is least accurate at low speed, so at takeoff compare it against GPS ground speed plus the estimated wind rather than trusting it raw. |
| Battery voltage | Logged raw, smoothed on the laptop. The measurement has to be right first: flight 1 on 2026-11-21 read 6.31–23.5 V, which no battery does ([post-flight](testing/flight/2026-11-21/post-flight.md)). Smoothing would hide that. |

### Controller data

**Bench-test the transmitter's logging before designing anything here.** An hour finds out
which of stick position, pilot command, trim, rate and gyro mode it records, how often, and
whether it timestamps them. The answer decides most of this section.

**Final output command needs servo taps whenever a gyro is on.** Spektrum's AS3X/SAFE
stabilisation is applied in the receiver (to confirm for our receiver), so the transmitter
cannot know what the servos were finally told.

- **Taps.** Y-split each servo signal (left aileron, right aileron, elevator, rudder, throttle,
  flaps if fitted) to an ESP32 input. Only signal and ground go to the ESP32, never servo power.
  Measure the receiver's signal voltage first: a series resistor if it is 3.3 V, a voltage
  divider if it is higher. The ESP32 times pulses in hardware (RMT, or the MCPWM capture units).
- **Deflection.** Pulse width to surface angle comes from a bench table per servo, measured at
  several pulse widths and applied on the laptop like the airspeed table.
- **Travel limits.** A command at a limit is a pulse at the transmitter's configured endpoint
  for that channel.

**Pilot command** comes from the transmitter log, or from a second receiver bound to the same
model and read by the ESP32 over serial (SRXL2), which puts it on the logger's own clock.
Whether Spektrum allows a second bound receiver is unknown.

**Syncing the transmitter log to the logger:**

- The logger stamps rows with GPS time, using the GPS's timing pulse (PPS).
- Before takeoff and after landing, the pilot flies a scripted stick sequence — three full
  aileron deflections, say. Align the transmitter's aileron channel to the tapped aileron signal
  over the whole sequence, not by matching one spike by eye. Doing it at both ends also
  corrects the two clocks drifting apart during the flight.
- So keep at least one tapped channel even if the transmitter turns out to log final outputs.

### Current and voltage

Two ways to measure; which one is open.

| | Power module | Hall-effect sensor and divider |
|---|---|---|
| Current | The module's analog current output | A sensor the battery lead passes through: nothing added to the power path, any range (50–200 A parts exist), electrically isolated from the logger |
| Voltage | The module's analog voltage output | A resistor divider on the logger board, fed by a thin fused wire from battery positive |
| Logger power | The module's 5 V output | A regulator on the board, or the receiver battery |
| Catch | Rated current: the original 3DR module measures to 60 A and is rated to 4S; the Holybro PM02 to 60 A continuous, 120 A for under 60 s. Which module we have is not recorded — read its label. | Zero offset drifts with temperature: re-zero whenever the arming plug is out, when current is exactly zero. Many run on 5 V with outputs up to 4.5 V: pick a 3.3 V part or divide. |

Either way:

- **Measure total current**: on the battery's main lead, before it splits to the ESCs. Regular
  class flies 2 or 4 motors from one battery, so two motors can draw about twice the 48 A
  measured on one ([Battery power calibration](records/battery-power-calibration.md)).
- **Filter each analog input** with a resistor and capacitor at the board, and twist each signal
  wire with a ground. Motor current coupling into these wires may be part of the 2026-11-21
  voltage spikes.
- **Calibrate against the inline power meter**, as the current factor was, and record it in
  [Battery power calibration](records/battery-power-calibration.md). A new board or chip
  invalidates the current factors anyway.

## Hardware

```mermaid
%%{init: {'theme':'base','themeVariables':{'primaryColor':'#FFFFFF','primaryTextColor':'#22252A','primaryBorderColor':'#1E467F','lineColor':'#6B7280','secondaryColor':'#E2E4E9','tertiaryColor':'#FFFFFF','fontFamily':'Montserrat, system-ui, sans-serif','fontSize':'14px','sectionBkgColor':'#E2E4E9','altSectionBkgColor':'#FFFFFF','gridColor':'#E2E4E9','todayLineColor':'#9B2335','taskBkgColor':'#2A78D6','taskTextColor':'#FFFFFF','taskTextOutsideColor':'#22252A','activeTaskBkgColor':'#1E467F','activeTaskBorderColor':'#1E467F','doneTaskBkgColor':'#E2E4E9','doneTaskBorderColor':'#6B7280','critBkgColor':'#9B2335','critBorderColor':'#9B2335'}}}%%
flowchart LR
    BAT["Flight battery"] -->|"main lead"| CUR["Current sensor<br/>on the main lead"]
    CUR --> PLUG["Red arming plug"] --> ESC["ESCs"] --> MOT["Motors"]
    CUR -.->|"analog current"| LOG
    BAT -.->|"voltage sense;<br/>logger power (option)"| LOG
    RXB["Receiver battery"] --> RX["Receiver"] --> SERVO["Servos"]
    RX -->|"servo signals, Y-split"| LOG
    RXB -.->|"logger power (option)"| LOG
    GPS["GPS and compass"] -->|"UART, PPS, I2C bus 2"| LOG
    PITOT["MS4525DO at the pitot"] -->|"I2C bus 2"| LOG
    subgraph LOG["Logger board"]
        S3["ESP32-S3 module"]
        IMU["IMU, barometer<br/>(I2C bus 1)"]
        SD["SD card"]
    end
```

### The logger

- **ESP32-S3.** The earlier move from the ESP32-C6 to the ESP32 was only because an ESP32 was
  on hand. The S3's built-in USB carries the console, flashing and JTAG debugging, which frees a
  serial port; it has two I2C controllers. Changing chip means re-measuring the battery
  calibration and re-checking every pin ([Native ESP-IDF firmware](records/native-esp-idf.md)).
- **IMU: LSM6DSO at ±16 g and 2000 °/s**, up from ±2 g and 250 °/s: both 2026-11-21 crash logs
  clipped at ±2 g, and clipped data breaks a filter. Read from the chip's FIFO at 100–200 Hz;
  the current 20 Hz is too slow for attitude estimation.
- **Binary log format.** CSV text is unlikely to keep up at that rate. Changing the log format
  means changing the logger, the CSV reader and the dashboard together
  ([Raw logging](records/raw-logging.md)).
- **Barometer: BME680**, as now, on the board.
- **Pitot sensor: a new MS4525DO, the 3.3 V version**, off the board near the pitot so its tube
  stays short. The current one is the 5 V version on the 3.3 V bus, which works without being in
  spec. Moving the probe, tubing or mount means a new wind-tunnel sweep
  ([Airspeed calibration](records/airspeed-calibration.md)).
- **GPS: an M10 module with a compass and an accessible PPS pin**, off the board on a cable, with
  a clear sky view and away from the ESC, motor and battery leads. Read its binary (UBX) position
  and velocity messages, which carry the accuracy estimates the estimator needs, not NMEA text.
- **Two I2C buses.** Bus 1, on the board: IMU and barometer. Bus 2, on cables: pitot sensor and
  compass, at 100 kHz, each signal twisted with a ground. A bad long wire then cannot take the
  IMU down. Bench-test bus 2 at the real wing length, next to a running servo.
- **Serial ports.** One for the GPS; one spare for **either** a second receiver **or** the SiK
  radio — not both.
- **SD card in a latching socket.** A card that falls out in flight disqualifies the flight
  (2027 rules §3.4).

### Power

Estimated draw, from typical figures for these parts and **not measured**: under 1 A at 5 V with
everything on, including WiFi, GPS, SD, radio and a second receiver; 0.3–0.4 A in flight with
WiFi off. Any supply from 2.25 A up covers it. Measure the full setup once with a USB power
meter, with WiFi on and the SD card writing.

- **Regulator on the board sized to about 1 A** for 3.3 V, and a **100–470 µF capacitor** at the
  5 V input: WiFi transmit spikes can otherwise reset the ESP32.
- **Power-path circuit** so USB and the external 5 V cannot feed each other on the bench.
- **Never power servos from the logger's supply.**
- **The logger must run while the plane is disarmed**, for WiFi setup and the IMU calibration.
  So it is fed from the receiver battery, or from the flight battery **upstream** of the arming
  plug. Ask the inspection lead whether a feed there passes. The flight battery option costs
  about 70 mAh for 20 minutes of setup with WiFi on — about 3% of a 2200 mAh pack.
- **Receiver battery option:** regular class must carry a separate receiver battery of at least
  1000 mAh, sized for all the servos (§2.23); the logger's draw then counts in that sizing.
- **Grounds:** the voltage divider needs the logger and the flight battery to share a ground.
  The ESC signal wires usually provide it; opto-isolated ESCs do not, so then run a ground with
  the sense wire.

### Placement

- The board sits at the CG, because the IMU is on it.
- The ESP32-S3 module's antenna at the board's edge with no copper beneath it. A carbon fibre
  fuselage may block WiFi; check what the fuselage is made of.
- The pitot out of the propeller's airflow.
- The compass and GPS away from current-carrying wires.

### The PCB

- **The ESP32-S3 as a module**, never the bare chip: the module handles the antenna, RF tuning
  and flash.
- **IMU and barometer as bare chips** on the board. Adafruit's and SparkFun's published breakout
  schematics are the reference circuits.
- **Pitot sensor and GPS off the board** on latching connectors (JST-GH). Use the Pixhawk pinout
  where one exists, so off-the-shelf cables fit; the standard Pixhawk GPS connector has no PPS
  pin, so that needs one more.
- **Two revisions.** The first is roomy, with test points and spare headers, so mistakes are
  fixed with a jumper wire; the second is compact and is the one that flies.
- **Check the assembler's stock for every part before the layout is finished.**
- **One design for both classes**, with parts left off for micro class (one motor, 3S
  ≤1000 mAh, §9.2).
- **The KiCad project goes in this repository.** Its files are text; the standards' CAD ban lists
  mechanical CAD, and `.step` models and the manufacturer `.zip` are already ignored. Confirm
  this reading with whoever owns the standards before the first commit.

### Live telemetry

Not planned now. The SiK radio code exists and is switched off
([Telemetry radio](records/telemetry-radio.md)), and at 57600 baud it cannot carry the
high-rate data anyway. Pilot-facing values — airspeed, battery voltage, current — are a later
option, most likely through Spektrum's own telemetry to the transmitter, which can speak alerts.
If the logger ever computes airspeed live for the pilot, the log still stays raw, and the
calibration constants still live in one place.

## Rules that bear on the logger

From the 2027 rules, [`reference/rules/`](../reference/rules/):

| Rule | What it means here |
|---|---|
| §2.7 | Stability augmentation is allowed in every class. |
| §2.8 | The failsafe cuts throttle to zero immediately on signal loss — set it that way in anything between the receiver and the ESC. |
| §2.21 | No power limiter is required in any class. |
| §2.22 | The arming plug is on the positive lead between battery and ESC. |
| §2.23 | Regular class: separate receiver battery, ≥1000 mAh, sized for all servos. Micro and advanced: battery or BEC. The receiver system works without the arming plug. |
| §2.24 | Receiver system on/off switch outside the aircraft. |
| §3.4 | Any component falling off disqualifies the flight. |
| §3.16 | All electronics count toward empty weight. |
| §7.3 | Regular class: 2 or 4 motors; one 4S battery, ≤2200 mAh. |
| §9.2 | Micro class: 1 motor; 3S battery, ≤1000 mAh. |

## Open decisions

| Decision | What it changes |
|---|---|
| **A Pixhawk on the regular class plane?** Allowed (§2.7; nothing in §7 restricts it). In the control path in manual mode it already logs IMU, GPS, its own EKF2 estimate, airspeed, battery, receiver inputs and servo outputs. Costs: weight, a single point of failure in the control path, failsafe and power set to §2.8 and §2.23. | If yes, the board only has to suit micro class. Decide before the schematic. |
| **A Pixhawk on micro class.** The team understands it is not allowed; neither the 2027 nor the 2026 rules say so, and the micro clarifications in `reference/` are about drag articles. Find the source. | Whether micro class needs the custom board at all |
| Power module or Hall sensor, and which part | The power connector and the analog inputs |
| Logger fed from the receiver battery or the flight battery | The power connector, and the receiver battery sizing |
| Motors and peak total current, per class | The current sensor's range |
| Second receiver or SiK radio on the spare serial port | One connector |
| Receiver model, its signal voltage, and whether it has SRXL2 | The servo tap circuit; whether a second receiver is possible |
| What the transmitter logs | Whether taps, a second receiver or both are needed |
| GPS module | The GPS connector |
| Fuselage material | Antenna placement; whether WiFi setup works installed |
| The definition of propulsion power | Whether RPM or thrust has to be measured |
| JTAG or USB flashing (`idf.flashType` is set to JTAG on one machine; on the ESP32 that uses GPIO12–15) | Pins kept free on the prototype |

## Order of work

The February flight flies a **development-board prototype**, not the PCB. The PCB is designed
from what that flight shows, and could not be designed, ordered and brought up by then anyway.
High-rate IMU logging to SD is the item most likely to surprise, so it goes first once the S3
arrives.

| When | Work |
|---|---|
| **2026-12-04 to about 2026-12-25**: finals and winter break, light | Order parts: an ESP32-S3 development board (Espressif's ESP32-S3-DevKitC-1 or similar), a 3.3 V MS4525DO, an M10 GPS with compass and PPS, a current-sensor candidate, a USB power meter, a logic analyzer. Bench-test the transmitter's logging. Settle the open decisions that need only reading or a multimeter. Start the estimator on attitude alone, using the 2026-11-21 logs — laptop only. |
| **Late December to January** | On the S3 board, one piece at a time: port the firmware (target, `pins.h`, console on USB); high-rate IMU, binary log, SD throughput; GPS with PPS; bus 2 at wing length; one or two servo taps, checked on the logic analyzer; current and voltage sensing and their calibration; the ground station reader for the new format. Write each bench test up under `testing/` ([Testing](../standards/testing.md)). |
| **Early February** | Install the prototype in the regular class plane. Ground checks: power meter reading; current and voltage with the motors at full throttle; WiFi range with the fuselage closed; GPS lock; taps against transmitter inputs. Write `pre-flight.md`. |
| **Around February** | First regular class flight test, with the prototype. `post-flight.md` the same day. |
| **After the February test** | The estimator with GPS on the flight data. PCB: schematic, review (a member, plus an agent checking every part against its datasheet), roomy first revision, order 5 and assemble 2–3, bring-up (power with no code running, then flashing, then one peripheral at a time), compact second revision. Wind-tunnel sweep for the new pitot mount once its position is fixed. |

The competition date is not in this plan. These windows are targets: the team puts the tasks
and dates in `tasks.md` and `milestones.md` ([Tasks and Timelines](../standards/tasks-and-timelines.md)),
and this section is cut once they are there.
