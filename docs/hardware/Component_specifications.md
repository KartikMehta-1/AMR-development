# AMR Component Specifications

PCB Revision-A power allocations: see
[device power budget](../../PCB/PCB_A_DEVICE_POWER_BUDGET.md). It distinguishes
logic 5 V, dedicated USB 5 V, and the separate Orin supply from the older Nano
shared-5-V arrangement below. Current allowances are not measured ratings.

PCB-A-to-PCB-B connector plan now uses separate J2 drive power and combined
J10 `PCB_B_POWER_CONTROL` for protected logic power plus control/data, replacing
J5. Dedicated supply/load-return contacts and signal references are required;
connector family, pin count, wire sizing and derated ratings remain TBD. This
has been reflected in the generic40-pin schematic symbol and current P4 logical
allocation; physical selection and electrical qualification remain pending.
See the PCB-A connector plan.

2026-10-09 [India parts selection](../../PCB/PCB_A_INDIA_PARTS_SELECTION.md)
records exact candidates/mates and manufacturer pin-function progress. Physical
selection/derating is not frozen: J8=20 positions,J10=40 remain logical capacity;
J2's candidate has6 solder pins for2 potentials. MOD2 TDK i1C and MOD3 TDK i6A
are conditional PCB-mounted module candidates, not replacements in KiCad yet.
Retain MOD1 XL4016 and U3 LM2596; current USB U9 nominal6 A does not approve8 A.

2026-09-25 [simplification baseline](../../PCB/PCB_A_REV_A_SIMPLIFICATION_PLAN.md):
STM normally remains powered with main. No STM power button/latch/shutdown
handshake; PCB-B and panel retain autonomous protection without software
switching. USB retains its UI-controlled protected switch; separate USB PGOOD
and duplicate digital rail-status circuits are deferred. Orin retains graceful
shutdown without automatic supply cutoff. U5/U6 TPS2553DBVR-1 and U9
TPS259480LYWPR are drawn provisional protection candidates, not a released BOM.
Current limits, R45, backfeed and thermal/footprint qualification remain open.
Existing LM2596 circuitry
remains unless a PCB-mounted module replacement is separately approved.

## 1. Drive Motor
**Model:** Z2D30-12GN  
**Gearbox:** 2GN 30K (30:1)

| Parameter | Value |
|------------|--------|
| Rated Power | 30 W |
| Rated Voltage | 12 V |
| Load Speed | 2800 rpm |
| No-load Speed | 3200 rpm |
| Motor Torque @ Load | ~0.102 N·m |
| Output Speed @ Load | ~93 rpm |
| Output Torque (Ideal) | ~3.07 N·m |
| Output Torque (70-80% Inom) | 2.15 - 2.46 N·m |
| Electrical Current | TBD-MEASURE; 30 W / 12 V is not valid as a rated-input-current claim unless the 30 W rating is confirmed as electrical input |

---

## 2. Motor Driver
**Model:** Cytron MDD20A (Dual Channel)

| Parameter | Value |
|------------|--------|
| Motor Supply | 6 - 30 V DC |
| Continuous Current / Channel | 20 A |
| Peak Current (Short-term) | 60 A |
| PWM Frequency | ~20 kHz |
| Logic Inputs | 0 - 5 V (DIR, PWM) |
| Channels | 2 |
| Notes | At high PWM frequencies, continuous current may reduce. |

---

## 3. Encoder
**Model:** HN3806-AB-600N (Incremental Optical)

| Parameter | Value |
|------------|--------|
| Pulses per Revolution | 600 PPR |
| Quadrature Output | A/B (up to 2400 counts/rev with x4 decode) |
| Supply Voltage | 5 - 24 V DC |
| Output Type | NPN Open-Collector |
| Shaft Diameter | 6 mm |
| Body Diameter | 38 mm |
| Max Speed | 5000 - 6300 rpm |
| Output Frequency | ~30 kHz |

Mounting and effective resolution
- Mount Location: Post-gearbox (wheel/output shaft) — confirmed
- Effective Counts/Rev with TIM encoder mode TI12 (target firmware setting): 2400 counts/rev
- Always verify effective counts/rev with a manual wheel-rotation bench test after timer/config changes.

---

## 4. Jetson Nano (Host Computer)
**Model:** NVIDIA Jetson Nano Developer Kit

| Parameter | Value |
|------------|--------|
| GPU | NVIDIA Maxwell, 128 CUDA cores |
| CPU | Quad-Core ARM Cortex-A57 |
| Memory | 4 GB LPDDR4 |
| Storage | microSD (OS and data) |
| Networking | 1G Gigabit Ethernet (RJ45) |
| USB | USB 3.0 + USB 2.0 (via dev kit carrier) |
| Camera | 2x MIPI CSI-2 (15-pin) connectors |
| Display | HDMI (per dev kit carrier) |
| GPIO Header | 40-pin (3.3 V logic: I2C, SPI, UART, GPIO) |
| Power Input | 5 V DC (barrel jack recommended) |
| Recommended Supply | ~5 V, 4-6 A (headroom for peripherals) |
| Typical Current Draw | 2-4 A depending on load/peripherals |
| Notes | Prefer powered USB hub for high-draw USB sensors (LiDAR/depth cam). |

---

## 5. LiDAR
**Model:** YDLidar G4 (2D 360°)

| Parameter | Value |
|------------|--------|
| Measurement Type | 2D planar, 360° scanning |
| Range | up to ~16 m (confirm per datasheet) |
| Scan Rate | ~5-12 Hz (adjustable) |
| Angular Resolution | ~0.5-1.0° (mode-dependent) |
| Interface | USB (USB-to-UART) or TTL UART |
| Power | 5 V DC, nominal ~0.5 A (peaks higher; confirm) |
| Mounting | Level, unobstructed 360° field of view |
| Notes | Use powered USB hub; route 5 V from sensor rail. Validate exact range and current from vendor docs. |

---

## 6. Depth Camera
**Model:** Intel RealSense D455 (Stereo Depth + RGB)

| Parameter | Value |
|------------|--------|
| Interface | USB 3.x (Type-C cable), UVC/UAC compliant |
| Power | 5 V via USB (use powered hub if unstable) |
| Baseline | ~95 mm (depth sensors; confirm) |
| FOV | Wide FOV; verify per D455 datasheet for exact degrees |
| Depth Resolution / FPS | e.g., 848x480 up to high fps; 1280x720 typical (confirm) |
| RGB | Integrated color sensor |
| Mounting | Rigid, vibration-damped; clear view ahead |
| Notes | Requires USB 3 bandwidth for full-rate depth. Confirm exact specs from Intel datasheet. |

---

## 7. Proximity Sensors
**Model:** HC-SR04 Ultrasonic (x4 units)

| Parameter | Value |
|------------|--------|
| Quantity | 4 |
| Power | 5 V DC |
| Interface | Digital trigger/echo (HC-SR04 compatible) |
| Range | ~2 cm to ~400 cm (typical); validate per batch |
| Update Rate | On-demand via trigger; duty-cycle to avoid crosstalk |
| Mounting | Corners/edges of chassis for obstruction detection |
| Notes | Use per-sensor staggered firing to prevent echo overlap; add small RC on echo if needed to tame ringing; level-shift echo to 3.3 V (HC-SR04 echo is 5 V). Decouple 0.1 uF + 10 uF at each module. |

---

## 8. IMU
**Model:** Adafruit BNO080 (9-DoF orientation fusion, STEMMA QT)

| Parameter | Value |
|------------|--------|
| Interface | I2C (STEMMA QT/Qwiic compatible) |
| Supply Voltage | 3.3 V (check board regulator if powering from 5 V) |
| Outputs | Orientation (quaternion), angular velocity, linear acceleration |
| Mounting | Rigidly mounted near base center; minimize vibration |
| Notes | Planned near-term wiring is STM I2C on `PB8/PB9` at 3.3 V logic, shared with the INA226 battery monitor. Keep leads short, share logic ground, and verify I2C address compatibility before firmware bring-up. |

---

## 9. Current Sensors
**Model:** a (+/-50 A bidirectional)

| Parameter | Value |
|------------|--------|
| Supply Voltage | 5.0 V recommended (ratiometric) |
| Output Type | Analog, ratiometric to Vcc (~Vcc/2 at 0 A) |
| Measurement Range | +/-50 A bidirectional |
| Sensitivity | ~40 mV/A at 5 V (module variant ACS758LCB-050B) |
| Bandwidth | Typ. up to hundreds of kHz (datasheet dependent) |
| Isolation | Hall-effect, galvanically isolated conductor |
| Interface to MCU | STM32 ADC via resistor divider (see pin map) |
| Quantity | 2 (Left and Right motor lines) |

Notes
- Choose the variant so nominal operating current is within 20-70% of full scale for good resolution; +/-50 A covers motor peaks with margin.
- Sensor output is centered at Vcc/2; firmware must subtract offset and apply sensitivity.
- With a 10k/20k divider, the ADC sees ~0-3.33 V for a 0-5 V sensor range; ensures 3.3 V ADC compliance. Sensitivity at ADC is ~26.7 mV/A after the divider.
- Add RC filtering post-divider to reduce PWM ripple; see wiring doc for recommended values.

---

## 10. Microcontroller
**Model:** STM32F401RE (Nucleo-F401RE board)

| Parameter | Value |
|------------|--------|
| Core | ARM Cortex-M4 @ 84 MHz with single-precision FPU |
| Flash / RAM | 512 KB Flash, 96 KB SRAM |
| Timers in use | TIM1 PWM (CH1/CH2), TIM2 encoder (right, 32-bit), TIM3 encoder (left, 16-bit) |
| ADC | ADC1 12-bit with DMA; channels PB0 (IN8) left current, PC1 (IN11) right current |
| UART | USART2 at 460800 bps for the STM-side micro-ROS custom transport |
| GPIO map | PA8/PA9 PWM, PB4/PB5 DIR, PA6/PA7 TIM3 enc, PA0/PA1 TIM2 enc, PA2/PA3 UART2, PA5 LED, PC13 button |
| Debug | ST-LINK/V2-1 onboard |
| Notes | Hosts the live AMR motor-control firmware and micro-ROS client; currently subscribes to per-wheel command topics and publishes wheel-state plus fault, safety, duty, and current-diagnostic topics |

---

## 11. Battery Pack
**Identification:** Front photo confirms Pro-Range, 4Cell 12.8 V, 18 Ah,
3C and printed -20 C to 60 C. Probable supplier-family match: IFR32650 4S3P
LiFePO4; exact installed SKU, revision and cell model remain unconfirmed.
See [battery power-path review](../../PCB/PCB_A_BATTERY_POWER_PATH_REVIEW.md).

| Parameter | Value |
|------------|--------|
| Nominal Voltage | 12.8 V (LiFePO4 4S) |
| Charge Voltage (full) | Recorded charger target 14.6 V +/-0.10 V; screen 14.7 V normal CV upper, not ripple/transient ceiling |
| Discharge Cutoff | Unknown installed BMS threshold/hysteresis and loaded minimum; older 10.0-10.5 V estimate is not a verified limit or robot shutdown setting |
| Capacity | 18 Ah |
| Max Continuous Discharge | `TBD-LABEL`; verify the installed BMS and pack rating before freezing the main fuse |
| Peak Discharge (short) | Depends on cells/BMS; referenced to pack's internal BMS capability |
| Main Robot Connector | XT60 (confirmed on installed AMR) |
| Charging Connector | Historical Nylon T record conflicts with public charger PDF table XT60; verify installed lead/polarity/current rating before connection |
| Notes | Nominal energy 230.4 Wh; 3C x18 Ah =54 A arithmetic, not verified BMS/assembly capacity. Printed temperature does not specify charge conditions. Do not confuse robot-discharge and charge connections. |

---

## 12. Battery Management System (BMS)
**Model:** Internal BMS recorded historically; exact model and specifications unknown.

| Parameter | Value |
|------------|--------|
| Series Cells Supported | 4S LiFePO4 (internal) |
| Continuous/Peak Current | Per pack design; not externally specified |
| Protections | OVP/UVP/OCP/SCP expected for protected-family pack, but exact installed thresholds/delays and temperature protection unverified |
| Balance Method | Unverified; do not treat passive balancing as confirmed installed evidence |
| Notes | Main-output P+/P- is the historical interface record, not an auxiliary pin map. User believes the unused connector has five wires; count/function/pinout unverified. Reserve future protected BMS communications OR protected multicell sensing after identification. Raw taps must not go directly to STM/INA226 or J8/J9/J10. No AFE or mate selected; no capacity/SOH claim from cell voltage alone. |

## 13. Charger
**Model:** Pro Range 4S LiFePO4 14.6 V 7 A with nylon T male

| Parameter | Value |
|------------|--------|
| Chemistry | LiFePO4, 4S |
| Charge Voltage | Public EV200 document: 14.6 V +/-0.10 V; actual unit and ripple/transients still require verification |
| Charge Current | 7 A |
| Connector | Filename/historical record Nylon T; PDF table XT60; actual lead unresolved |
| Notes | PDF recommends 30 Ah and has inconsistent power/connector fields; not approval for this 18 Ah pack. Verify BMS charge limits, wiring and charging temperature. No guaranteed charge time from 18 Ah/7 A arithmetic. |

---

## 13A. Power Distribution Fuses

These are provisional Revision A values. Final selection must be no larger than
the verified ampacity of the smallest downstream wire, connector, switch,
relay/contact, PCB path or converter, and must be checked against measured
continuous current, inrush and ambient temperature.

| Path | Provisional value | Fuse style | Status |
|------------|--------:|------------|--------|
| Main battery positive | 30 A | 32 V MIDI/AMI bolt-down holder mechanically assembled on PCB-A within 150 mm of the battery/XT60 connection; studs/busbar carry current | Candidate; 40 A only after BMS, wire, switch and measured-peak verification |
| Main-control feed upstream of master contact | 1 A | PCB or replaceable 32 V fuse | Candidate pending master-relay coil and precharge selection |
| Drive/MDD20A input | 15 A | 32 V ATO/ATC | Candidate pending motor startup/stall measurement |
| XL4016E1 arm input | 7.5 A | 32 V ATO/ATC | Candidate pending converter inrush and thermal measurement |
| 7.5 V arm output | 7.5 A | 32 V ATO/ATC or inline | Candidate pending representative arm-motion measurement |
| Orin converter input | 15 A | 32 V ATO/ATC | Placeholder until actual converter is selected |
| LM2596S logic input | 3 A | 32 V ATO/ATC | Candidate pending measured 5 V load |
| Powered USB converter input | 5 A | 32 V ATO/ATC | Reserved/optional |
| Relay coils, displays and monitoring | 2 A | 32 V ATO/ATC | Candidate pending relay selection |

The main-fuse candidate is Littelfuse MIDI 498-series 30 A or equivalent. For
PCB-mounted ATO fuses, use a four-terminal holder rated for the branch current;
Littelfuse ATO-FLR four-pin holders are rated 22.5 A continuous. Keep spare
fuses accessible and label each branch function and rating on the silkscreen and
enclosure.

The operator main switch is a maintained low-current ON/OFF or key switch. It
commands a PCB-A master power relay/e-switch through the separately protected
1 A control feed; it does not carry the robot's 30 A bus current. PCB-A reserves
a hardware precharge path for the combined converter/compute input capacitance.
Actual bus-power indication must be driven from the master-relay load side.

---

## 14. Legacy Pack Voltage Display
**Model:** DSN-DVM/DUM-368 (2-wire or 3-wire LED voltmeter)

| Parameter | Value |
|------------|--------|
| Supply/Input Range | ~4.5 - 30 V DC (self-powered from measured line) |
| Display | 0.36 in LED, typically red |
| Accuracy | ~±1% FS (verify per batch; calibrate if needed) |
| Wiring | 2-wire: Red = V+, Black = GND (senses its own supply). 3-wire variant: Red = V+, Black = GND, Yellow = sense (tie to Red if single-line). |
| Mounting | Panel mount with bezel; cutout sized for module |
| Notes | Prototype/DNP fallback. Connect after the main power switch so the display is off when the robot is off; fuse the feed if run separately. Treat this as display-only unless the exact module datasheet proves it has a separate telemetry output. The 3-wire sense lead, if present, is normally an input to the display, not an output to STM/Jetson. |

### 14.1 Planned Hybrid Operator Panel

Current design: [PCB-C operator-panel plan](../../PCB/PCB_C_OPERATOR_PANEL_PLAN.md).
PCB-C is planned, not yet drawn or qualified. Main and mushroom controls should
use manufacturer PCB-terminal options, supported by the enclosure rather than
unsupported solder joints. The 2026-10-08 physical target is main, mushroom,
recessed STM Reset and Orin graceful shutdown/wake. Drive/Arm motion Enable/Disable
and guarded fault reset are UI functions; no physical USB service switch or
independent STM power switch. See the
[control architecture](../../PCB/PCB_CONTROL_ARCHITECTURE.md). Interfaces and
power-rearm/controller-loss behaviour still require qualification.

E-stop candidate only: [Schlegel FRPVKOOIP](https://www.schlegel.biz/en/frpvkooip/frpvkooip),
listed with PCB connection, pull release and 2 NC + 1 NO. Confirm full ratings,
positive-opening characteristics, approvals and mechanical drawings before
selection; two NC branches are not certified redundant safety. NO may provide
separate conditioned E-stop status. Main-switch exact model remains TBD.

- Retain direct hardware LEDs for main power, e-stop active/tripped, drive
  power present, arm power present and critical fault. These are not UI motion
  permission indicators. Arm UI Disable retains torque rather than freeing servos.
- Use one replaceable graphical display for pack/arm voltage-current-power,
  drive-bus voltage, left/right motor current, 7.5 V/5 V/3.3 V rail health,
  Orin/STM state and diagnostic messages.
- Mount visible LEDs, the replaceable display interface and controls on
  PCB-C/the enclosure panel. Retain PCB-A local service LEDs and hardware
  status drivers. No extra panel MCU assumed; LED parts/current budget TBD.
- PCB-A provides protected power and hardwired control/status signals. PCB-B/STM
  provides the display data stream. The display must not participate in the
  hardwired e-stop or actuator-power-removal path.
- Final display, panel controller and communication physical layer are
  `TBD-SELECT`; prefer a differential serial link when the harness runs near
  motor or converter wiring.
- One display/UI connection to PCB-A is selected, with data passed through to
  PCB-B. J8 UI plus J9 hardwired safety is the provisional split; one combined
  entire-panel connector remains undecided. USB switching is on PCB-A via
  guarded UI/STM requests; E-stop leaves compute, logic and USB powered.

---

## 15. Planned Battery Telemetry Monitor
**Model:** INA226 I2C current/voltage/power monitor integrated on PCB-A with a
four-terminal SMD shunt on the same board; high-current copper qualification pending

| Parameter | Value |
|------------|--------|
| Status | Planned |
| Bus Voltage Range | Suitable for 12.8 V LiFePO4 pack; INA226 class supports up to 36 V bus voltage |
| Current Measurement | Switched system-bus shunt; exact part, thermal/pulse rating and calibration remain unqualified |
| Current source value | RSH1 CSS4J-4026R-1L00F1mOhm;24A gives24mV/0.576W;30A gives30mV/0.9W. Maker8W at70C terminal is not board ampacity; recalibrate before commissioning |
| Interface | Planned I2C to STM32 on `PB8/PB9`; CubeMX/firmware changes required |
| Placement | Four-terminal SMD shunt on PCB-A after main relay and fuse, before branch distribution; appropriately qualified power copper carries load current |
| Intended Telemetry | Switched system-bus voltage/current/power; excludes upstream F2 master-control consumption. Not complete whole-pack current/energy accounting |
| Planned ROS Topics | `/amr_stm/battery_voltage_mv`, `/amr_stm/battery_current_ma`, `/amr_stm/battery_power_mw` |
| Shield Components | 3.3 V I2C pull-ups around 4.7 kOhm unless breakout pull-ups already exist; 22-100 Ohm optional SCL/SDA series damping; 100 nF local decoupling; fused/current-limited VBUS sense tap; optional 10-100 Ohm shunt-sense series resistors plus 10-100 nF differential filter near INA226 |
| STM-side Wiring | PCB-A `SCL` to `PB8/D15`, `SDA` to `PB9/D14`, plus logic reference and ground; independent Kelvin traces connect SMD shunt sense pads to INA226; `VBUS` uses a protected load-side tap |
| Notes | Do not pass main current through INA226, STM or headers. Separate force and Kelvin copper at the shunt. Source package selection does not establish assembled board ampacity. |

---

## 13. DC-DC Converters
The existing arm module is mechanically incorporated into PCB-A for the first
prototype while the 5 V stage is integrated directly. The final Orin supply
remains a separate module/daughtercard selection.

### 13.1 SO-101 Arm 7.5 V Supply
**Model:** REES52 XL4016E1 adjustable buck module on a mechanically supported PCB-A carrier/landing for the first prototype; integrated 7.5 V stage is the target after current and thermal validation
| Parameter | Value |
|------------|--------|
| Input | 12.8 V nominal 4S battery bus |
| Output | 7.5 V, set and verified with a meter before connecting the arm |
| Current | Manufacturer advertises 8 A maximum but recommends below 5 A for long-term use; sustained high load requires forced airflow |
| Ripple/Noise | Higher than branded supplies; consider extra output caps if needed |
| Notes | Provisional supply for one six-servo SO-101 arm. PCB-A must mechanically support it and avoid a separate chassis-to-regulator harness. Fuse the input, retain airflow, and measure current, output droop, and temperature during representative arm use. It is a buck-only converter and cannot generate a 19 V Orin rail from the battery. |

### 13.1a Powered USB Extension / Hub
**Model:** TBD powered USB extension/hub
| Parameter | Value |
|------------|--------|
| Data Interface | USB data link to Jetson Nano / future Orin carrier |
| Power Input | Regulated 5.0 V from Jetson/USB buck/boost branch |
| Purpose | Power LiDAR, RealSense, and other USB peripherals without drawing their 5 V load from Jetson USB ports |
| Notes | Use separate branch fuse where practical; verify polarity, backfeed behavior, cable quality, and USB 3 bandwidth before connecting RealSense |

### 13.2 Logic 5 V Supply
**Model:** LM2596S buck stage integrated directly on PCB-A
| Parameter | Value |
|------------|--------|
| Input | Battery pack |
| Output | 5.0 V |
| Max Current | LM2596 IC rating is 3 A; practical assembled-module current must be thermally verified and derated |
| Notes | Powers STM32 board, monitoring, and low-current sensors. Implement input/output filtering, catch diode, inductor, feedback and thermal copper directly on PCB-A from the regulator design; do not use for the SO-101 arm or Orin input. |

### 13.2a Jetson Orin NX Supply
**Model:** `TBD-SELECT` dedicated boost or buck-boost module
| Parameter | Value |
|------------|--------|
| Input | 4S LiFePO4 battery range, after a dedicated branch fuse |
| Output | Match the exact installed Orin carrier input; 19 V is the current reference-carrier target |
| Notes | XL4016E1 and LM2596S are both buck-only and cannot regulate 12.8 V up to 19 V. Keep compute powered through e-stop and qualify input range, transient response, EMI, thermal margin, and low-battery behavior before selection. |

### 13.3 Sensors 12 V Supply (Optional)
| Parameter | Value |
|------------|--------|
| Input | Battery pack |
| Output | 12.0 V |
| Max Current | TBD |
| Notes | Only needed if any sensor requires 12 V |

---

## 15. Jetson Soft Power Button
**Model (suggested):** Bulgin MP0045/1E2-C (12 mm anti-vandal, momentary N.O., IP67, no LED)

| Parameter | Value |
|------------|--------|
| Type | Momentary, normally-open pushbutton |
| Mounting | 12 mm panel cutout (threaded body with nut) |
| Contacts | SPST N.O., rated for low-voltage signal use (PWR_BTN to GND) |
| Interface | Wire across Jetson Nano PWR_BTN and GND pins (header); no power switching |
| Ingress | IP67 (front face) |
| Notes | Use for graceful Jetson start/stop; does not cut 5 V rail. Any similar 12 mm N.O. momentary switch works; omit LED to keep wiring simple. |
