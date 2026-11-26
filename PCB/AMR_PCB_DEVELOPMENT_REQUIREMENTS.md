# AMR PCB Development Requirements

Status: Phase 0 electrical baseline and active Revision-A schematic development  
Initial baseline: 2026-08-25  
Last updated: 2026-10-13
Scope: AMR base with one SO-101 arm and Jetson Orin NX compute

This document is the working requirements baseline for the AMR power, safety,
controller, and motor-interface PCBs. Values marked `TBD-MEASURE` must be
measured on the current robot before fuse, converter, connector, copper, or
thermal ratings are frozen.

## 1. Confirmed Architecture Decisions

- 2026-10-13: User-approved Orin and USB converter integration directly onto
  PCB-A, retaining TDK I1C2W010A120V-001-R and TI TPSM63610RDFR packaged modules
  and their selected support circuits. Separate daughtercards/IN-OUT harnesses
  are not required in the final assembly. MOD1 arm supply remains unchanged.
  Preserve existing fused inputs, shunts and U9 protected hub path; separate
  schematic sheets do not imply separate physical PCBs. Implementation and
  verification state is in the [task packet](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md).
  This approval does not close carrier voltage, USB protection coordination,
  package/assembly, thermal/current or fabrication qualification.

- 2026-10-10 source-design continuation: main F1 now has a nominal external
  positive-fuse-loop header interface, not MIDI stud PCB solder lands. Phoenix
  1720796/1777833 links RAW+ to external fuse0498030.M/supported04980900ZXT
  holder and FUSED+ back to PCB-A. Both poles are positive.30A remains provisional;
  short shielded unfused path, positive-loop coding, hot ampacity and supported
  holder/lug/crimp/torque qualification are mandatory. No hot-plug or bypass.
  This supersedes the historical F0 mechanically-on-PCB mounting assumption.
  [Current layout progress](PCB_A_LAYOUT_PROGRESS.md) records nominal interfaces,
  not release ratings; the electrical graph and PCB-B/C panel allocations are unchanged.

- 2026-10-09: Reserve future use of the believed five-wire battery auxiliary
  interface only after its real function/pinout is identified. Raw4S taps, if
  present, require protected high-impedance multicell sensing, not direct STM
  ADC/I2C or logic-harness routing. No AFE/mate/physical pins selected; battery
  telemetry is not a replacement BMS or a capacity/SOH guarantee.
  [India parts register](PCB_A_INDIA_PARTS_SELECTION.md) now proposes relay,
  connector and PCB-mounted converter candidates without native substitutions.
  Preserve P4, hardwired emergency paths and UI-only motion permissions.

- 2026-10-08 source-completion baseline: connector P4 adds provisional Sheet07
  auxiliary window/supervisor/opto sensing, panel LED sinks and floating DNP
  Orin contact pass-through. Final XML/ERC/PDF results are recorded in the build
  log. PCB-B local2.2k status pull-down and separate local3.3V receiver bias,
  PCB-C remote470ohm1% EOL/dedicated contact pair and five470-ohm lamp limiters are
  mandatory unbuilt endpoints. J8.11 is protected lamp supply, not return.
  The fault lamp is request-only; controller-loss watchdog remains deferred.
  Four INA226 channels now cover system/arm/Orin/USB. U5/U6/U9 are drawn draft
  protection candidates. Ratings, brownout/off-current, interface parts and
  B/C endpoint qualification remain open; no hardware or fabrication approval.

- 2026-10-08 final power-return decision: emergency release restores drive/arm
  power automatically with valid supply and power inhibits LOW. STM owns drive
  motion permission and Orin owns arm permission; both remain disabled until
  fresh UI Enable. User confirms no SO-101 movement from power-up alone; retain
  commissioning verification. PCB-A K4/K6 self-hold/start interfaces removed,
  J9.5/.8 no-connect and root synchronized. Firmware/Orin work deferred until
  board design; controller-loss and reset/status qualification remain pending.

- 2026-10-08: Adopt [clean-panel control architecture](PCB_CONTROL_ARCHITECTURE.md)
  and [connector plan](PCB_A_CONNECTOR_PLAN.md), now superseded by its P4
  source-completion contracts. Physical controls are main,
  mushroom, recessed STM Reset and Orin graceful shutdown/wake. Drive/Arm
  Enable/Disable move to UI motion permission, not power switching; arm stop
  retains holding torque. Emergency interruption stays hardwired with separate
  conditioned status to STM; Orin must latch arm execution disabled. Boot/reset,
  emergency recovery and fault clear require fresh motion Enable, never old
  command resume. Power-rearm/controller-loss/servo-startup behaviour remains
  unqualified. This explicitly supersedes physical NC Disable / NO Enable,
  manual relay-start and no-STM-reset-button requirements elsewhere below;
  those describe the earlier schematic baseline, not new wiring instructions.
  No KiCad, firmware or runtime change is made by the architecture update.

- 2026-09-25: Adopt the [Revision-A simplification baseline](PCB_A_REV_A_SIMPLIFICATION_PLAN.md).
  STM remains normally powered with main power. No STM power button, latch or
  shutdown request/acknowledgement; keep autonomous PCB-B/panel protection.
  Retain UI-only USB switching and Orin graceful shutdown without automatic
  supply cutoff. Defer duplicate digital rail-status and separate USB PGOOD
  circuits; retain telemetry and hardware indication. Startup/reset/power-loss,
  held-Enable and fault-clear interlocks remain unvalidated design gates.

- Merge J5's protected logic supply/load return into J10 `PCB_B_POWER_CONTROL`;
  retain J2 separately for drive power. J10 needs dedicated rated power contacts,
  managed return paths, signal references and sufficient interface capacity.
  Final pin count/part/pinout are TBD; no hot-plug operation is assumed. Retire
  J5 is now retired without renumbering other connectors in the schematic.
- Panel follow-up: plan PCB-C as the operator-panel/interconnect board; final
  size/build depends on selected components and mechanical layout. Operator-facing
  main/drive/arm/E-stop/fault LEDs belong on PCB-C/the panel, with hardware
  status conditioning on PCB-A; retain small PCB-A service LEDs. Display
  control remains with PCB-B/STM. Prefer PCB-terminal main and mushroom controls
  with enclosure mechanical support. See PCB_C_OPERATOR_PANEL_PLAN.md and
  PCB_A_CONNECTOR_PLAN.md for allocation;
  no third-board fabrication, new MCU or combined safety/UI plug is committed.
- 2026-09-24: Add protected electronic USB-hub power control on PCB-A,
  commanded by PCB-B/STM through a guarded UI maintenance action. E-stop
  alone keeps USB powered; cycling requires a safe stopped/actuator-disabled
  state, followed by device/readiness checks and no automatic re-enable.
  No physical USB service switch: user selected UI-only control. See the agreed behavior and
  open switch register in [PCB_A_CONNECTOR_PLAN.md](PCB_A_CONNECTOR_PLAN.md).
  Component selection, boot/reset defaults, feedback, backfeed prevention,
  connector allocation and firmware remain unimplemented design work.
- 2026-09-24 follow-up: retain separate physical NC Drive Disable and Arm
  Disable buttons in their hardwired permission chains. Display/UI uses one
  connector to PCB-A, with data passed internally to PCB-B/STM; the hardwired
  safety-switch harness remains separate unless the entire-panel connector
  scope is explicitly expanded. STM power-request is now removed; the exact
  Orin button/interface and UI fault-reset implementation remain unresolved.
- Use one SO-101 follower arm with six 7.4 V STS3215 servos.
- Regulate the 4S battery bus to 7.5 V for the arm.
- Use the existing REES52 XL4016E1 adjustable buck module as the provisional
  7.5 V arm supply and the existing LM2596S module for the low-current 5 V
  logic/sensor rail.
- Use the Jetson Orin NX 16 GB engineering-reference developer kit as the final
  on-robot compute platform.
- Revision A keeps the Nucleo-F401RE and Cytron MDD20A as replaceable modules,
  but PCB-A must eliminate the loose power-distribution harness: battery entry,
  main/branch fusing, drive/arm power relays, shunts, monitoring, enable logic,
  a master power relay/e-switch, and the 5 V logic regulator are assembled on
  PCB-A.
- Provide an exact mechanically supported PCB-A mounting/interface solution for
  the existing XL4016E1 arm regulator, with the integration footprint designed
  so a validated on-board 7.5 V power stage can replace it without changing the
  robot harness. The goal is no separate chassis-to-regulator input/output
  harness in the finished assembly.
- The Orin converter should become a PCB-mounted module or dedicated plug-in
  power daughtercard after its exact model is selected; keep it external only
  for the first prototype if thermal or availability evidence requires it.
- Revision A adds custom integrated power/safety and STM/I/O carrier PCBs.
- A bare STM32 and custom dual H-bridge are later options after measured current,
  thermal, and EMI evidence exists.
- Hardware e-stop removes both drivetrain and arm actuator power. Compute,
  logic, diagnostics, and monitoring remain powered while the main switch is on.
- Drive and arm require separate manual enable actions after an e-stop or power
  cycle. Releasing the e-stop must not automatically energize either actuator.
- Use the STM32 on PCB-B as the telemetry aggregator for the future operator
  display. The display is an operator-information surface, not part of the
  hardwired e-stop or actuator-power-removal path.
- Retain direct hardware indication for main power, e-stop state, drive enabled,
  arm enabled, and critical fault. A display or STM communication failure must
  not hide the physical actuator-enable state.
- Revision A plans PCB-C with a replaceable display module. PCB-A provides
  protected panel power, switch/LED interfaces and display-data pass-through
  from PCB-B, so the display/UI has one connection to PCB-A. A single connector
  for the entire panel including safety circuits is still open. Do not solder
  the final display directly to PCB-A.

## 2. Battery Identification

2026-10-09 evidence update: the installed front-label photo confirms Pro-Range,
18000 mAh, 4Cell 12.8V 3C and printed -20 C to 60 C. Exact IFR32650 cells,
4S3P topology and LiFePO4 chemistry remain the probable supplier-family match,
not information established by the front label. BMS ratings remain unconfirmed.
See [battery power-path review](PCB_A_BATTERY_POWER_PATH_REVIEW.md).
The charger document's 14.6 V +/-0.10 V gives a provisional 14.7 V normal
CV-upper scenario, not an absolute transient maximum; its connector/power
table is inconsistent and the installed charger/lead still needs confirmation.
Printed pack temperature does not establish charging limits. Proposed enclosure
screens use 40 C exterior / 60 C local electronics air, NOT a battery allowance.

The repository previously recorded only the electrical description, charger,
and connectors. Those records match this currently listed product:

- Probable model: Pro-Range IFR 32650 12.8 V 18000 mAh 3C 4S3P protected
  LiFePO4 battery pack.
- Nominal voltage: 12.8 V.
- Capacity: 18 Ah.
- Nominal energy: 230.4 Wh.
- Probable supplier configuration: 4S3P, IFR 32650-class cells; installed revision unconfirmed.
- Full-charge target: 14.6 V for a 4S LiFePO4 pack.
- Advertised discharge rate: 3C, corresponding to 54 A at 18 Ah.
- Main robot discharge connector: XT60, confirmed from the installed system.
- Auxiliary connector: user now believes five wires; older5/6-pin record remains
  unverified. Identify function/pinout before choosing protected telemetry/sensing.
- Charger recorded as Pro-Range EV200 14.6 V, 7 A LiFePO4 with Nylon T male;
  public PDF table instead says XT60. Verify actual lead; do not assume an
  adapter or authorize a charging arrangement from the filename alone.

Online references:

- Battery listing: https://robu.in/product/pro-range-ifr-32650-lifepo4-18000mah-12-8v-4s3p-protected-battery-pack-3c/
- Charger datasheet: https://robu.in/wp-content/uploads/2024/12/Pro-Range-Charger-4S-LiFePO4-14.6V-7A-with-Nylon-T-Male-1-1.pdf

The 3C cell/pack claim does not prove the continuous-current capability of the
installed BMS, connector, pigtail, or pack assembly. Their verified continuous
and short-duration ratings remain `TBD-LABEL`. Main fuse sizing must not use
54 A until those ratings are confirmed from the physical label or vendor.

Do not connect the auxiliary 5/6-pin connector to the PCB until its pinout is
confirmed. Treat it as possible cell taps, temperature sensing, or BMS wiring.

### 2.1 Provisional Fuse Schedule

Historical reference table below is NOT current KiCad numbering. Use current
native F1 main, F2 master control, F3 drive, F4 arm input, F5 arm output,
F6 Orin, F7 logic, F8 USB (populated intended feed), F9 safety. F8 was formerly
DNP; source correction keeps the same provisional5A element. See the issue register.
At warm enclosure temperature, screen the candidate 30 A MIDI against its
typical 24 A load figure at 65 C; this is not a guaranteed trip/current limit.
Do not increase fuse rating from 3C arithmetic. A fuse rating alone does not
prove energy coordination with the weakest downstream component.

Fuse values below are Revision A starting values. They are not frozen until the
battery BMS rating, installed wire sizes, connector ratings, relay/contact
ratings, converter inrush, and measured load profiles are known. Every fuse
must be rated for DC use at 32 V or higher and must protect the lowest-rated
downstream conductor or component.

| Ref. | Protected path | Provisional fuse | Style/location | Selection basis and freeze condition |
| --- | --- | ---: | --- | --- |
| F0 | Battery to PCB-A master relay/e-switch and robot bus | 30 A | MIDI/AMI bolt-down holder mechanically assembled on PCB-A, within 150 mm of the XT60/battery positive connection; current transfers through studs/busbars, not ordinary pads | Starting limit for the present drivetrain, arm and compute branches. Increase to 40 A only if measured combined peaks cause nuisance opening and the BMS, XT60 harness, master switch element, shunt, wire and distribution bus are all verified for it. |
| F0A | Always-available main-control feed after F0 and before the master contact | 1 A | PCB fuse or replaceable 32 V fuse | Powers only the panel main-control switch, master-relay coil/driver, and precharge controller. It must remain powered while the master contact is open. Final value depends on relay-coil and precharge current. |
| F1 | Drive branch to drive safety contactor and MDD20A | 15 A | ATO/ATC 32 V branch fuse | Existing motors are about 5 A combined at rated load; startup/stall remains `TBD-MEASURE`. Do not size from the MDD20A's much larger maximum capability alone. |
| F2 | XL4016E1 arm-converter input | 7.5 A | ATO/ATC 32 V branch fuse | Protects the converter-input wiring while allowing a provisional less-than-5 A arm-output load and short transients. Validate converter input surge and temperature. |
| F3 | 7.5 V arm output after relay/shunt | 7.5 A | ATO/ATC 32 V or inline output fuse | Protects the servo harness and bus adapter. Confirm against measured multi-joint motion and grip peaks; do not defeat the fuse to tolerate a sustained stall. |
| F4 | Orin converter input | 15 A | ATO/ATC 32 V branch fuse | Provisional for an approximately 80 W reference-carrier input including low-battery and conversion-loss margin. Recalculate after selecting and measuring the actual Orin converter. |
| F5 | LM2596S 5 V logic/sensor converter input | 3 A | ATO/ATC 32 V branch fuse | Protects the low-current converter branch. Final value depends on actual 5 V load, wire and module thermal limit. |
| F6 | Powered USB/peripheral converter input | 5 A | ATO/ATC 32 V branch fuse | Reserved until the USB power architecture and converter are selected. Populate only if this is a separate branch. |
| F7 | Safety relay coils, displays and monitoring | 2 A | ATO/ATC 32 V branch fuse | Keeps control/indication wiring separately protected. Verify coil inrush after selecting the relays/contactors. |

Use a Littelfuse MIDI 498-series 30 A fuse or equivalent for F0. For PCB-mounted
branch fuses, use ATOF/ATO 287-series or equivalent with a four-terminal PCB
holder whose continuous rating is at least the branch current; the Littelfuse
ATO-FLR four-pin holder is rated 22.5 A continuous, whereas its one-pin variant
is only rated 11 A continuous. Do not substitute an unverified low-cost holder
on the 15 A branches.

Fuse references:

- Littelfuse MIDI 32 V fuse datasheet: https://www.littelfuse.com/assetdocs/littelfuse_automotive_bolt_down_fuse_midi_32v?assetguid=b55e8034-180d-40f6-a0a7-bebc2d4a94f5
- Littelfuse ATOF 32 V blade fuse datasheet: https://www.littelfuse.com/~/media/automotive/datasheets/fuses/passenger-car-and-commercial-vehicle/blade-fuses/littelfuse_atof_datasheet.pdf
- Littelfuse ATO-FLR PCB holder: https://www.littelfuse.com/products/fuse-blocks-fuseholders-and-fuse-accessories/automotive-and-commercial-vehicle-fuse-holders/ato-flr.aspx

## 3. Revision A Board Partition

### 3.1 PCB-A: Power, Safety, and Monitoring

Responsibilities:

- Protected battery entry and branch distribution.
- Main fuse interface and service-disconnect interface.
- Total-pack current, voltage, and power measurement.
- Hardwired e-stop loop.
- Independent drive-enable and arm-enable latch/control interfaces.
- Fused outputs for drivetrain, arm, Orin compute, logic/sensors, and USB loads.
- Pack and arm voltage-display outputs retained as prototype/DNP options.
- Conditioned voltage-sense outputs for master/system bus, switched drive bus,
  unswitched 7.5 V arm-regulator output, 5 V logic output, and 3.3 V monitoring
  output. Reserve Orin output-voltage or converter-power-good monitoring after
  the final Orin converter is selected.
- Protected power and hardwired status/control interfaces for a separate
  operator-panel PCB.
- Clearly marked test points and branch status indicators.

The main high-current path should use bolted terminals, busbars, bolt-down
shunts, or appropriately rated heavy-copper assemblies. It must not rely on
ordinary thin PCB traces or small pluggable terminal blocks.

### 3.2 PCB-B: Nucleo and Robot I/O Carrier

Responsibilities:

- Nucleo-F401RE module headers and ST-LINK access.
- PWM/DIR interface to the MDD20A.
- Left/right encoder connectors, pull-ups, filtering, and protection.
- Two provisional `ACS758LCB-050B` individual motor-current sensors, one in
  series with one output lead of each MDD20A motor channel, plus their 5 V
  supply, decoupling, 5 V-to-3.3 V analog conditioning, filtering and STM32 ADC
  interfaces. These circuits shall be added when PCB-B is designed; final
  sensor range, package/module implementation and high-current geometry remain
  subject to motor-current measurements and layout review. Locate the sensors
  in a dedicated PCB-B drive-power edge zone immediately beside the MDD20A
  motor-output terminals and the corresponding motor connectors, separated from
  the Nucleo, encoder inputs and other quiet logic circuitry.
- E-stop, drive-enable, and arm-enable status inputs.
- I2C interface for the IMU and power monitors.
- STM acquisition of the PCB-A rail-sense signals, INA226 alerts, relay/status
  feedback and Orin status. Fast motor-current acquisition remains on native
  STM ADC channels; slow rail-voltage inputs may use remaining STM ADC channels
  or a reviewed external ADC after the complete PCB-B pin budget is reconciled.
- A robust serial link to the operator-panel controller. The physical layer is
  `TBD-SELECT`; prefer a differential link such as RS-485 or CAN when the panel
  harness is routed near motor or converter wiring. Do not route off-board SPI
  or rely on I2C over a long panel cable.
- Four proximity-sensor connectors and 5 V-to-3.3 V echo conditioning.
- micro-ROS UART/USB routing, protected logic power, and test points.

### 3.3 PCB-C: Operator Panel and Interconnect

- Six confirmed physical controls: maintained main, latching mushroom, separate
  NO Drive/Arm Enable and NC Drive/Arm Disable buttons.
- Prefer PCB-terminal main and mushroom parts, supported by the enclosure;
  operating force must not be carried by unsupported PCB solder joints.
- Operator-facing main/drive/arm/E-stop/fault LEDs; optional STM/Orin status.
  Hardware drivers remain on PCB-A; retain its useful local service LEDs.
- Replaceable display interface and appropriate local decoupling/protection.
  No additional MCU assumed; safety contacts bypass all display electronics.
- UI-only USB power control. No STM power button. Orin graceful request/wake
  interface and UI fault reset still require detailed design/qualification.
- J8 UI and J9 safety connector split is provisional; one whole-panel connector
  remains open. Full plan: [PCB_C_OPERATOR_PANEL_PLAN.md](PCB_C_OPERATOR_PANEL_PLAN.md).

### 3.4 Board-Mounted and Retained Modules

- Cytron MDD20A dual brushed-DC motor driver.
- Nucleo-F401RE.
- REES52 XL4016E1 adjustable buck module, configured for the 7.5 V arm rail and
  mechanically assembled to PCB-A in the first prototype, or replaced by a
  validated on-board XL4016-class power stage before fabrication.
- LM2596S 5 V regulator implemented directly on PCB-A rather than as a separately
  wired module, subject to schematic, thermal, and EMI review.
- Orin NX power converter mounted to PCB-A or a keyed plug-in daughtercard after
  selection; an external converter is a prototype fallback, not the target.
- SO-101 bus-servo adapter.

PCB-A also assembles the master power relay/e-switch, branch-fuse holders, drive
and arm relays, pack and arm shunts, both INA226 devices, enable-latch and
coil-driver circuits, protected voltage sensing, indicators, and high-current
input/output connectors. The main
fuse holder and high-current shunts may be mechanically bolted to PCB-A, but
their load current must transfer through studs, busbars, or validated heavy
copper rather than ordinary solder pads.

### 3.4 Existing DC-DC Module Constraints

| Module | Revision A assignment | Design constraint |
| --- | --- | --- |
| REES52 XL4016E1 | 12.8 V nominal battery bus to 7.5 V SO-101 arm rail | Buck only. REES52 advertises 8 A maximum but recommends operation below 5 A for long-term use and a fan for sustained high load. Treat 5 A as a provisional continuous ceiling until the installed module is tested. |
| LM2596S module | Battery bus to 5.0 V Nucleo, monitoring, and low-current sensors | Buck only. The LM2596 IC is rated up to 3 A, but the assembled module's inductor, diode, heatsinking, and airflow set the practical limit. Do not use this rail for the arm or Orin. |
| Orin converter | Dedicated protected compute supply | `TBD-SELECT`. Neither existing module can produce 19 V from a 12.8 V nominal battery because both are step-down converters. Use a separately qualified boost or buck-boost supply unless the exact installed Orin carrier is verified for direct battery input. |

Module references:

- REES52 XL4016E1 module: https://rees52.com/products/xl4016e1-dc-4-40v-to-dc-1-25-36v-8a-buck-converter-voltage-regulator-36v-24v-12v-to-5v-rs1884
- XL4016E1 IC datasheet: https://www.xlsemi.com/datasheet/XL4016-EN.pdf
- LM2596 product page and datasheet: https://www.ti.com/product/LM2596 and
  https://www.ti.com/lit/ds/symlink/lm2596.pdf

## 4. Power and Safety Topology

```mermaid
flowchart LR
  B[4S LiFePO4 battery] --> F[Battery-proximal main fuse]
  F --> KM[PCB-A master power relay/e-switch]
  KM --> PS[100 A / 75 mV pack shunt]
  PS --> PDB[Protected distribution bus]
  PS -. Kelvin sense .-> IP[INA226 pack monitor]

  PDB --> FC[Fused compute branch]
  FC --> C19[Regulated Orin supply]
  C19 --> ORIN[Jetson Orin NX]

  PDB --> FL[Fused logic branch]
  FL --> L5[LM2596S 5 V logic buck]
  L5 --> STM[Nucleo + sensors + monitoring]

  PDB --> KD[Drive safety relay/contactor]
  KD --> MDD[Cytron MDD20A]
  MDD --> DM[Left and right drive motors]

  PDB --> A75[REES52 XL4016E1 7.5 V buck]
  A75 --> KA[Arm safety relay/load switch]
  KA --> AS[20 A / 75 mV arm shunt]
  AS --> ARM[SO-101 bus adapter + six servos]
  AS -. Kelvin sense .-> IA[INA226 arm monitor]

  ESTOP[NC latching e-stop] -. drops both coils .-> KD
  ESTOP -. drops both coils .-> KA
  DEN[Manual drive enable] -. energizes only KD .-> KD
  AEN[Manual arm enable] -. energizes only KA .-> KA
  F --> F0A[1 A main-control fuse]
  F0A --> MSW[Maintained panel main switch]
  MSW --> KMC[Master coil driver and optional precharge]
  KMC -. commands .-> KM
```

## 5. E-Stop and Enable Requirements

### 5.1 Main Power Control and Service Isolation

- Use a low-current panel main-control switch to command a master power
  relay/e-switch assembled on PCB-A. Do not route the 30 A bus to the operator
  panel and back.
- Feed this circuit through F0A, a provisional 1 A fuse connected after F0 but
  before the master contact, so the switch and coil driver can energize the
  otherwise-open master relay.
- The master power element is downstream of the battery-proximal main fuse and
  removes all downstream battery-fed rails when switched off.
- Use a maintained two-position ON/OFF switch or key switch. An illuminated
  switch may use a separate load-side status input so it indicates actual bus
  power rather than only the commanded state.
- The master relay/e-switch must operate without firmware. Reserve a precharge
  resistor plus bypass-relay/MOSFET option, controlled by bus-voltage feedback,
  to limit Orin and converter input-capacitor inrush. Populate or bypass it only
  after measuring total bus capacitance and turn-on current.
- Monitor its commanded and load-side voltage states so a welded or failed
  switch element can be detected during validation.
- Pack voltage display is connected after the main switch so it is dark when the
  robot is fully off.
- Unplugging the XT60 or removing the main fuse is the service-isolation method;
  the panel main-control switch is not a guaranteed physical isolation point.
- The main control is not the operational e-stop.
- If the maintained switch is left ON when the XT60 is reconnected, compute and
  monitoring may power up, but the drive and arm relays must remain de-energized
  until their separate manual enable actions occur.

### 5.2 E-Stop

- Use normally-closed, de-energize-to-safe contacts in the actuator relay-coil
  circuit.
- Pressing e-stop drops both the drive and arm actuator relays without software.
- Drive-motor VM is removed from the MDD20A.
- Regulated 7.5 V is removed from the SO-101 servo bus.
- Nucleo senses e-stop on `PB10`, forces wheel commands to zero, and latches the
  existing e-stop fault behavior.
- Orin, Nucleo logic, diagnostic telemetry, and voltage/current monitoring stay
  available while the main switch remains on.
- The arm output must discharge to a safe residual voltage in a defined time.
  Add a bleeder or active discharge path if regulator/output capacitance keeps
  the servo rail energized after the arm relay opens.

### 5.3 Drive Enable

- Separate momentary physical enable input and visible enabled indicator.
- The e-stop loop and drive-safety state must be healthy before the drive relay
  can latch.
- Software may inhibit or drop drive enable but must not automatically energize
  it after reset or e-stop release.
- STM motor enable, stale-command timeout, fault latch, current protection, and
  ROS safety supervision remain additional layers; they do not replace the
  hardware power cut.

### 5.4 Arm Enable

- Separate momentary physical arm-enable input and visible enabled indicator.
- Arm enable controls the post-regulator 7.5 V servo-power relay/load switch.
- The bus-servo communication adapter may remain connected to Orin while servo
  actuator power is disabled, provided the adapter does not back-power the arm
  rail; this must be verified.
- Software may inhibit or drop arm enable but must not automatically energize it
  after reset or e-stop release.

## 6. Voltage and Current Visibility

### 6.1 Panel/Local Indication

- Use a hybrid operator panel: direct hardware LEDs for main power, e-stop
  active/tripped, drive enabled, arm enabled, and critical fault, plus one
  replaceable graphical display for telemetry and diagnostic text.
- Safety and enable LEDs shall be driven from conditioned real hardware states.
  The STM may mirror them on the display, but neither the display nor its data
  link is allowed to become the only indication or the safety-control path.
- Retain the existing pack-voltage panel display and the planned post-relay arm
  voltage display as prototype or DNP fallback options. They may be omitted from
  the final panel after the graphical-display path is validated.
- Mount the display and human-operated controls at PCB-C/the enclosure panel.
  Prefer purpose-designed PCB-terminal main/mushroom controls; switch and
  E-stop operating forces must be carried by the specified mechanical supports,
  not unsupported PCB solder joints.
- PCB-A provides protected panel power and hardwired status/control wiring.
  PCB-B/STM provides display data through PCB-A. A single display/UI connection
  to PCB-A is selected; merging safety contacts into the same plug remains open.
  Keep display data routing separated from switching nodes and safety contacts.
- The display shall remain useful while Orin is booting, shutting down or
  unavailable; Orin must not be the sole display controller.

### 6.2 Switched System-Bus Measurement

- Device: INA226 powered from 3.3 V logic.
- Shunt: Bourns CSS4J-4026R-1L00F, 1 milliohm, four-terminal SMD;
  manufacturer Rev01/26 rates8W at70C TERMINAL, not ambient. Local draft
  footprint selected; copper, solder, thermal and pulse qualification remain.
- Placement: after F1 and K1, before downstream branch distribution.
- Measurement: switched system-bus voltage, current and power. RSH1 excludes
  the upstream F2 master-control branch; this is not complete whole-pack
  current/coulomb counting. Topic names below remain planning names, not proof
  that upstream consumption is measured.
- Preliminary I2C address: `0x40`; verify strap configuration.
- Existing planned topics:
  - `/amr_stm/battery_voltage_mv`
  - `/amr_stm/battery_current_ma`
  - `/amr_stm/battery_power_mw`

Design screen: at30A the selected1 milliohm shunt develops30mV and dissipates
0.9W. INA226 nominal full-scale is81.92A. Being inside its range does not qualify shunt, terminals,
fuse or assembly for that current. Final thermal/pulse and physical ratings
depend on actual BMS, protection and mounting evidence.

### 6.3 Manipulator Measurement

- Device: second INA226 powered from 3.3 V logic.
- Shunt: Vishay WSK25125L000FEA,5 milliohm1%1W four-terminal,
  assembled on PCB-A with Kelvin pads routed independently of load current.
  At7.5A:37.5mV/0.28125W; nominal INA226 full-scale16.384A.
  Main/arm calibration must use1m/5m, replacing provisional0.75m/3.75m.
- Placement: after the 7.5 V regulator and arm safety relay, before the SO-101
  bus-servo adapter.
- Measurement: actual arm-bus voltage, current, and power.
- Preliminary I2C address: `0x41`; verify address straps and bus conflicts.
- Candidate topics:
  - `/amr_stm/arm_voltage_mv`
  - `/amr_stm/arm_current_ma`
  - `/amr_stm/arm_power_mw`
  - `/amr_stm/arm_enabled`
- Route the INA226 alert output to a test point and optional hardware-inhibit
  input. Do not make it an automatic arm trip until thresholds, dwell, recovery,
  and nuisance-trip behavior are validated.

The INA226 supports 0-36 V bus measurement, a +/-81.92 mV shunt range, and 16
programmable I2C addresses. Datasheet:
https://www.ti.com/lit/ds/symlink/ina226.pdf

### 6.4 Rail and Actuator-Bus Voltage Supervision

PCB-A shall provide the following low-bandwidth voltage-health signals. Each
divider must use 1% resistors, filtering, a protected output, and a marked test
point. Final ratios must keep the destination below its absolute maximum during
the highest credible rail or regulator-fault voltage, not merely at nominal
output. The final ADC-side series resistor and clamps belong close to the PCB-B
ADC or external-ADC input.

| Signal | Measurement point | Purpose | Status |
| --- | --- | --- | --- |
| `SYS_BUS_SENSE_DIV` | After the master power contact | Master contact failed-open/welded-state feedback and system-bus presence | Existing on Sheet 01 |
| `DRIVE_BUS_SENSE_DIV` | After the drive safety relay | Drive power confirmation, e-stop/disable verification and drive-voltage telemetry | Existing on Sheet 03 |
| `ARM_7V5_UNSW_SENSE_DIV` | XL4016 output before the arm safety relay | Distinguish converter health from arm-relay state | Add on Sheet 06 |
| Arm INA226 VBUS | `ARM_PWR_OUT_POS` after the arm relay/shunt path | Actual voltage delivered to the SO-101, plus arm current and power | Existing on Sheet 05 |
| `LOGIC_5V_SENSE_DIV` | LM2596 output | Logic/sensor brownout and regulator-health visibility | Add on Sheet 06 |
| `MON_3V3_SENSE_DIV` | AP2112K output | INA226/I2C monitoring-rail health | Add on Sheet 06 |
| `ORIN_PWR_SENSE_DIV` or `ORIN_PGOOD` | Selected Orin converter output | Compute-supply presence and shutdown diagnostics | Reserve; freeze with converter |

Do not add INA226-class current monitoring to every low-power rail in Revision A.
The pack monitor already includes their consumption. Voltage health is sufficient
for the 5 V and 3.3 V rails unless bench evidence identifies a separate current
or energy-budget requirement.

If `MON_3V3_SENSE_DIV` is measured by an ADC whose reference is the same 3.3 V
rail, use the STM internal reference and/or a dedicated voltage supervisor
instead of treating a ratiometric ADC reading as independent evidence. If the
Nucleo ADC reference remains separate from the PCB-A AP2112K monitoring rail,
the divided analog measurement is valid. PCB-B must document the final choice.

### 6.5 STM Telemetry and Display Contract

The STM is the single telemetry source for the graphical operator display. The
intended data set is:

- INA226 pack voltage/current/power and arm voltage/current/power over I2C.
- `PACK_MON_ALERT_N` and `ARM_MON_ALERT_N` as separate GPIO/interrupt inputs.
- System-bus, drive-bus, logic 5 V, monitoring 3.3 V, and optional Orin-supply
  health from conditioned analog or power-good inputs. Pre-relay 7.5 V ADC
  sensing is deferred for Rev A; use TP7 and post-relay arm INA226 telemetry.
- Left/right ACS758 motor currents from PCB-B native ADC channels.
- Conditioned e-stop, main-power, drive-enabled, arm-enabled, inhibit and relay
  feedback states.
- Orin heartbeat, boot/shutdown acknowledgement or power-good state through a
  reviewed message or discrete interface.

The STM may derive voltage warnings, relay-command-versus-voltage mismatch,
motor-current imbalance, approximate motor power, rail-health flags and display
status summaries. Display traffic should normally update at approximately
5-10 Hz and must not add blocking work to the 100 Hz motor-control loop. Fast
overcurrent, stall, e-stop and actuator-power removal remain local safety/control
functions and never wait for the display.

Candidate future ROS telemetry names include
`/amr_stm/system_bus_voltage_mv`, `/amr_stm/drive_bus_voltage_mv`,
`/amr_stm/arm_regulator_voltage_mv`, `/amr_stm/logic_5v_mv`, and
`/amr_stm/monitor_3v3_mv`. These names and publish rates are provisional until
firmware and ROS consumers are implemented together.

## 7. Preliminary Power Budget

Device-by-device supply assignments and provisional converter targets are now
in [PCB_A_DEVICE_POWER_BUDGET.md](PCB_A_DEVICE_POWER_BUDGET.md). It supersedes
the older combined STM/sensor/USB TBD row: logic allocation is 1.28 A at 5 V
(2 A converter target); separate USB allocation is 4.60 A at 5 V (8 A target,
including 2 A future-audio reservation and leaving 3.4 A spare);
Orin assembly allocation is 63 W (75 W continuous converter target). These
are design allowances, not measurements or validated fuse/thermal ratings.

| Load | Continuous planning value | Peak/transient value | Status |
| --- | ---: | ---: | --- |
| Battery | 12.8 V, 18 Ah, 230.4 Wh | 3C claim = 54 A | BMS/connector rating `TBD-LABEL` |
| Drive motors | Electrical demand `TBD-MEASURE`; 30 W nameplate may be shaft power | Startup/obstruction `TBD-MEASURE` | Do not treat 30 W / 12 V as verified rated electrical current |
| SO-101 arm | Six servos; about 3.9 A if all draw rated 0.65 A | 15 A theoretical simultaneous stall | XL4016E1 module provisional ceiling: less than 5 A continuous; actual motion profile `TBD-MEASURE` |
| Orin NX module | 10-40 W module power mode | Carrier/peripherals require margin | Dedicated compute branch |
| STM, sensors, panel and monitoring | 6.4 W allocated at LOGIC_5V | Inrush `TBD-MEASURE` | 10 W logic converter design target |
| USB peripherals, hub and future audio | 23 W allocated | USB/camera/audio inrush `TBD-MEASURE` | Separate40W converter reserve, U9 nominal6A limit; F8 populated intended feed,5A hot/inrush rating unqualified; converter tolerance/OVLO coordination open |

The PCB-side arm branch, relay/load switch, shunt, fuse holder, wiring, and
connector should tolerate a controlled 15 A short-duration transient so the
board does not preclude a later higher-current regulator. This does not make the
existing XL4016E1 module a 15 A source: the current module remains provisional
at less than 5 A continuous, subject to airflow, temperature, voltage-droop, and
motion-profile measurements. Final converter, fuse, and current-limit ratings
will be based on measured pick/place, hold, and obstruction currents rather
than theoretical simultaneous stall alone.

The existing 19 V reference target is conditional on the exact installed carrier.
Use a dedicated protected compute branch with a PCB-mounted converter or
daughtercard; external wiring is a prototype fallback. The 75 W continuous /
90 W transient design targets do not verify carrier input requirements or
startup behavior. Compute power is not removed by e-stop.

Rev-A simplification on 2026-09-24: defer the extra pre-relay
`ARM_7V5_UNSW_SENSE_DIV` block mentioned earlier in this document. Keep TP7
for manual regulator checks and use U2 for post-relay arm voltage/current/power.
The 5 V and 3.3 V divider blocks remain required. The PCB-A monitor 3.3 V
rail must not be paralleled with the Nucleo's local 3.3 V output.

## 8. Required Measurements Before Schematic Freeze

1. Photograph the battery label, both power connectors, and auxiliary connector.
2. Record battery BMS continuous and peak current ratings, if present.
3. Photograph the installed REES52 XL4016E1 module and record its board variant,
   heatsink, fan/airflow, wire size, and connector type. Confirm the LM2596S
   module's board variant and present output setting.
4. Measure the arm regulator output with the arm idle, holding pose, moving one
   joint, moving a representative multi-joint trajectory, gripping, and a brief
   guarded high-load case.
5. Capture average, peak, duration, and minimum rail voltage for each arm case.
6. Measure Orin input voltage/current during idle, camera use, manipulation
   inference, and maximum intended power mode.
7. Measure left/right drive startup and representative loaded currents.
8. Record existing e-stop, enable, main switch, display, relay, fuse, connector,
   and wire part numbers or clear photographs.

Any live arm or base-motion measurement requires supervised hardware approval
and a bounded test procedure. Source-only PCB design does not establish hardware
readiness.

## 9. Phase Gates

### Phase 0 - Requirements

- This baseline exists.
- Close battery/BMS, regulator, switchgear, connector, mechanical, and measured
  current `TBD` items.

### Phase 1 - Power/Safety Schematic

- Draw PCB-A sheets for battery entry, protection, actuator relays, branch
  fusing, dual current monitoring, rail-voltage supervision, indicators,
  operator-panel power/status, and connectors.
- Use `PCB/PCB_A_POWER_SAFETY_KICAD_PLAN.md` as the KiCad sheet, placement,
  routing, and review sequence.
- Review failure states before layout.

### Phase 2 - Nucleo/I/O Carrier Schematic

- Draw PCB-B sheets for Nucleo headers, MDD20A interface, encoders, current-sense
  analog inputs, PCB-A rail-sense acquisition, proximity conditioning, I2C,
  e-stop/enable status, display-link physical layer, and test points.
- Reconcile the complete ADC/GPIO/peripheral pin budget before assigning the new
  rail-sense signals. Keep `PB0 / ADC1_IN8` and `PC1 / ADC1_IN11` reserved for
  left/right motor current unless a synchronized firmware/pin-map redesign is
  explicitly approved.

### Phase 3 - Layout and Fabrication Review

- Freeze stackup and copper only after measured currents and connector ratings.
- Complete ERC, DRC, thermal, voltage-drop, creepage, assembly, and harness
  reviews.

### Phase 4 - Bench Bring-Up

- Current-limited, no-actuator bring-up first.
- Validate rails, displays, relay logic, e-stop drop-out, shunt calibration, and
  communications before connecting motors or servos.

### Phase 5 - Supervised Robot Integration

- Separate drivetrain, arm, compute, and combined-load acceptance checks.
- Do not infer hardware readiness from schematic or bench-only validation.
