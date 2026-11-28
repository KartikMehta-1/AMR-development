# PCB-A Power, Safety, and Monitoring - KiCad Plan

## Current control architecture update 2026-10-08

Use [PCB_CONTROL_ARCHITECTURE.md](PCB_CONTROL_ARCHITECTURE.md) and connector
draft P3 for current control requirements. Physical Drive/Arm Enable/Disable
buttons and manual-start latch assumptions below describe the earlier design.
The new panel target is main, mushroom, STM Reset and Orin graceful power request;
UI controls motion permission without cutting actuator supply. Emergency release
restores power automatically with valid supply and power inhibits LOW; both
motion permissions stay OFF until fresh UI Enable. Sheets 03/04 now use direct
emergency-return gate/coil feeds, with K4/K6 start/self-hold removed; Sheet 07
and root start interfaces are removed. Seven sheets and unaffected circuits
are preserved. Firmware is deferred until board design. Reset/status conditioning,
controller-loss behaviour and hardware qualification still need completion.

Status: Proposed Revision A implementation plan  
KiCad target: 9.x  
Initial date: 2026-08-25; simplification update: 2026-09-25

Current scope: [Revision-A simplification baseline](PCB_A_REV_A_SIMPLIFICATION_PLAN.md).
STM stays powered with main power; no STM button/latch/shutdown handshake.
Retain autonomous PCB-B/panel protection and UI-controlled hub switching.
Defer duplicate digital rail-status circuits and optional separate USB PGOOD.
Keep existing telemetry/hardware LEDs and close reset/power-loss/held-Enable
safety gaps before layout. Existing U3 logic buck remains; a PCB-mounted module
is only an option, not an instruction to replace it or introduce loose wiring.

Current panel plan (2026-09-24): [PCB_C_OPERATOR_PANEL_PLAN.md](PCB_C_OPERATOR_PANEL_PLAN.md).
PCB-C carries enclosure-supported PCB-connected controls and visible LEDs;
PCB-A retains power/safety circuitry, hardware LED drivers and service LEDs.
Use the current connector plan for pin reservations, not historical lists.

2026-09-24 supply-plan update: use
[PCB_A_DEVICE_POWER_BUDGET.md](PCB_A_DEVICE_POWER_BUDGET.md) for device
assignments and provisional capacities. The PCB-mounted USB-converter
boundary is now drawn on Sheet 06 (MOD3, USB_AUX_FUSED_POS to USB_5V); F8 stays
DNP until implementation. USB/peripheral target is now 5 V / 8 A, with
protected hub/auxiliary output branches; review F8's input fuse and output
copper/connectors for this capacity rather than reusing the preliminary
PWR_5A width as approval. The extra pre-relay arm divider mentioned below is
deferred for Rev A; retain TP7 and post-relay INA226. The actual newly placed
sense parts are R28/R29/C18/TP12 (5 V) and R30/R31/C19/TP13 (3.3 V).

## 1. Board to Start First

2026-09-24 USB-control follow-up: add a protected electronic hub switch on
PCB-A between USB_5V and J6/HUB_5V_PROT. Plan its power circuit with the Sheet 06
USB converter/output stage and its control/feedback connectors on Sheet 07;
import new hierarchical interfaces into the root only after they are defined.
PCB-B/STM owns the guarded UI request. J7 stays independently protected/spare;
audio is intended through a compatible hub port. User selected UI-only USB
control (no physical service switch), physical Drive/Arm Disable buttons and
single display/UI connector to PCB-A. Electrical defaults remain open.
Before freezing J8/J10, resolve the remaining shutdown/reset/interface
and panel decisions in [PCB_A_CONNECTOR_PLAN.md](PCB_A_CONNECTOR_PLAN.md).
This is planned work, not a schematic change or component qualification.

Start with **PCB-A: Integrated Power, Safety, and Monitoring**. It defines the battery,
fuse, actuator-isolation, converter, current-sense, display, and control
interfaces needed by every later board. It can be built and bench-tested with
the Nucleo-F401RE, Cytron MDD20A, and SO-101 adapter retained as replaceable
modules while eliminating most point-to-point power wiring.

Do not start with the existing `PCB/AMR_pcb/AMR_pcb.kicad_sch`. That KiCad 9
project is a partial bare-STM32 design and is currently locked by an open KiCad
session. Preserve it as a possible later bare-MCU board seed. Create PCB-A as a
new project, proposed path:

`PCB/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro`

## 2. Revision A Integration Boundary

Assemble on PCB-A:

- Board-mounted XT60 input or a mechanically strain-relieved XT60 pigtail landing
  directly at the board edge.
- 30 A MIDI main-fuse holder mechanically mounted to PCB-A, using studs and a
  bolt-on busbar rather than ordinary copper traces for the 30 A path.
- PCB-mounted master power relay/e-switch controlled by a low-current panel
  switch, with load-side voltage feedback for failed/welded-state detection.
- An F0A always-available 1 A protected control tap upstream of the master
  contact. Precharge remains DNP pending inrush/contact-rating evidence; do not
  require a bus-ready comparator without selecting the actual topology.
  Firmware is not part of the master turn-on path.
- All ATO branch-fuse holders.
- Drive and arm PCB power relays, with coil drivers, suppression and auxiliary
  contact/voltage feedback. Exact relays must be DC-rated and thermally verified.
- Pack and arm shunts physically assembled on PCB-A with true Kelvin routing.
- Both INA226 monitors and all sensing/filter/address components.
- Hardware enable latches, voltage-presence sensing, status LEDs and panel
  interfaces. The operator display is not a safety device; hardwired e-stop and
  enable indication remains independent of STM/display operation.
- The LM2596S 5 V logic converter as an on-board regulator circuit.
- The existing XL4016E1 module using a mechanically supported carrier/landing
  arrangement for the first prototype, or an integrated 7.5 V power stage if
  measurements and layout review support freezing it.
- A reserved high-current module/daughtercard interface for the Orin converter.

Keep off-board only where accessibility, mechanical load or unresolved thermal
design requires it:

- Battery pack and load devices.
- Operator controls belong on PCB-C/the enclosure panel. Prefer main and
  mushroom variants with PCB terminals and manufacturer-specified mechanical
  support; keep operating forces off unsupported solder joints.
- Nucleo-F401RE, Cytron MDD20A, Orin carrier and SO-101 adapter.
- Orin converter in the first prototype only if its final module is not selected.

The emergency-stop contacts remain directly wired into the on-board drive and
arm relay-coil safety chains. Firmware may monitor or inhibit them but is not
required to remove actuator power.

## 3. KiCad Hierarchical Schematic

Create these sheets before PCB placement:

| Sheet | Contents |
| --- | --- |
| `00_top.kicad_sch` | System ports, sheet connections, power-domain overview and off-board component boundaries |
| `01_pack_entry.kicad_sch` | XT60 entry, mechanically mounted main fuse/busbar, F0A control fuse, PCB master power relay/e-switch, low-current maintained panel-switch input, precharge option, reverse-polarity strategy, TVS, on-board pack shunt and pack-display output |
| `02_branch_fuses.kicad_sch` | F1 drive, F2 arm input, F4 Orin, F5 logic, optional F6 USB and F7 safety/monitor branch holders |
| `03_drive_safety.kicad_sch` | Drive enable latch, e-stop series permission, coil driver/flyback, PCB power relay, contact-state/voltage feedback and MDD20A power output |
| `04_arm_safety.kicad_sch` | Arm enable latch, e-stop series permission, coil driver/flyback, PCB power relay, on-board arm shunt, discharge circuit, F3 output fuse and servo-power output |
| `05_current_monitoring.kicad_sch` | On-board pack/arm shunts, INA226 circuits, address straps, filters, alert test points, VBUS protection and true Kelvin routing |
| `06_regulators_logic.kicad_sch` | On-board LM2596S 5 V supply, XL4016E1 carrier/integrated-stage boundary, Orin power-module interface, AP2112K 3.3 V monitor rail, pre-relay 7.5 V/5 V/3.3 V voltage-sense blocks, optional Orin power-good/sense boundary, LEDs and service test points |
| `07_connectors.kicad_sch` | Harness pinouts to PCB-B, converters, contactors, optional legacy voltage displays, hybrid operator panel, MDD20A, arm adapter and chassis ground/star point |

The top sheet must make the hardwired safety path obvious. The Nucleo may sense
or inhibit an enable circuit, but it must not be required for the e-stop to drop
the drive and arm contactor coils.

## 4. Proposed Board Interfaces

Minimum connector groups:

- `J1 BATTERY_IN`: board-mounted/strain-relieved XT60 feeding the on-board main
  fuse and pack-shunt busbar assembly.
- `J2 DRIVE_OUT`: on-board-relay-switched, fused battery and return to MDD20A.
- `J3 ARM_OUT`: on-board-regulated, relay-switched, monitored and fused 7.5 V
  output to the SO-101 bus.
- `J4 ORIN_OUT`: output from the board-mounted or plug-in Orin converter to its
  carrier.
- J5 is retired by plan: move its protected PCB-B logic supply/load return
  into J10; keep J2 as the separate drive-power connector.
- `J8 PANEL_UI`: protected panel power/return, hardware LED signals, display
  data pass-through and any approved low-current shutdown controls to PCB-C.
- `J9 PANEL_SAFETY_SWITCHES`: main command, one E-stop NC contact per actuator
  branch, separate NO Enable and NC Disable circuits. Not a certified redundant
  dual-channel safety architecture. Combined J8/J9 plug remains undecided.
- `J10 PCB_B_POWER_CONTROL`: dedicated `PCB_B_5V_PROT` supply and `PACK_NEG`
  load-return contacts, separate signal references, I2C
  SCL/SDA, separate INA226 alerts, e-stop sense,
  drive inhibit, arm inhibit, `SYS_BUS_SENSE_DIV`, `DRIVE_BUS_SENSE_DIV`,
  `LOGIC_5V_SENSE_DIV`, `MON_3V3_SENSE_DIV`, optional
  `ORIN_PWR_SENSE_DIV`/`ORIN_PGOOD`, and the selected panel data pair when it is
  passed through PCB-A, plus capacity for planned hub control/feedback and
  optional Orin/health interfaces. Separate digital drive/arm/main rail-status
  inputs are deferred; use existing telemetry for display, not safety proof.
  No STM shutdown request/acknowledgement. Exact pinout/ADC allocation remains pending.
  Do not parallel PCB-A LOGIC_3V3 with the Nucleo supply. J10's existing 40-pin
  symbol is only a placeholder; finalize capacity and contact ratings first.
- `TP_PACK_SHUNT` and `TP_ARM_SHUNT`: Kelvin test points at the on-board shunts;
  main current remains confined to busbar/heavy-copper geometry and does not
  enter the INA226 quiet area.

Use keyed, locking connectors for all signal harnesses and physically different
connector families or keying for battery, 7.5 V, 5 V, and logic ports.

J10 carries protected 5 V logic power and conditioned low-voltage control/data.
Raw battery or unscaled converter voltages must not cross J10; drive supply
travels separately through J2. Provide
enough ground pins beside analog signals and the display-data pair; do not use a
single small signal-ground pin as the return for panel LEDs, display power and
all analog measurements.

### 4.1 Added PCB-A Telemetry Nets

| Net | Origin | Destination/handling |
| --- | --- | --- |
| `SYS_BUS_SENSE_DIV` | Existing Sheet 01 divider after master contact | PCB-B slow ADC/external ADC; master-state diagnostics |
| `DRIVE_BUS_SENSE_DIV` | Existing Sheet 03 divider after drive relay | PCB-B slow ADC/external ADC; drive-state diagnostics |
| `ARM_7V5_UNSW_SENSE_DIV` | Deferred for Rev A; use TP7 and post-relay INA226 | No additional PCB-B ADC allocation currently required |
| `LOGIC_5V_SENSE_DIV` | New Sheet 06 divider at LM2596 output | PCB-B slow ADC/external ADC |
| `MON_3V3_SENSE_DIV` | New Sheet 06 divider at AP2112K output | PCB-B slow ADC/external ADC or replace with supervisor/VREFINT strategy |
| `ORIN_PWR_SENSE_DIV` / `ORIN_PGOOD` | Reserved Sheet 06 converter boundary | Freeze after exact Orin converter selection |
| `PACK_MON_ALERT_N` | Sheet 05 INA226 U1 | Separate PCB-B GPIO/interrupt input |
| `ARM_MON_ALERT_N` | Sheet 05 INA226 U2 | Separate PCB-B GPIO/interrupt input |

The source dividers and RC filters belong on PCB-A near the rails being sensed.
The final series resistor, clamps and ADC-reference decision belong at the PCB-B
receiver. Divider ratios remain provisional until the maximum credible fault
voltage and selected ADC absolute maximum are documented.

## 5. PCB Placement Zones

Place mechanical constraints first: board outline, four mounting holes, edge
connector access, fuse-removal clearance, screwdriver access and enclosure
keep-outs. Then use these zones:

1. **Power-entry zone:** strain-relieved XT60, MIDI fuse, M5 studs, pack shunt and
   bolt-on positive/negative busbars at one short edge.
2. **Fuse-bank zone:** branch holders in one accessible row, with ratings and
   destinations readable while installed.
3. **Drive zone:** PCB drive relay, suppression, feedback and drive output next
   to F1.
4. **Arm zone:** XL4016 carrier/power stage, PCB arm relay, arm shunt, discharge
   and F3 next to F2.
5. **Compute/logic zone:** plug-in Orin power interface, on-board LM2596S stage
   and optional USB supply near their fuses, away from motor and relay wiring.
6. **Quiet measurement zone:** both INA226 devices, filters, address straps and
   test points at the opposite edge from contactor coils and high-current loops.
7. **Control-panel zone:** e-stop/enable/LED and PCB-B connectors along a
   low-current edge.

Partition the XL4016E1, LM2596S and Orin power zones with their switching loops,
inductors and heatsinking at the board edge. Keep the INA226 devices and Kelvin
routes at the opposite edge with ground shielding and no switching nodes below
them.

## 6. Preliminary Stackup and Routing Rules

Use a 4-layer board for Revision A unless fabrication cost forces a reviewed
2-layer alternative:

- L1: components, short high-current branch pours and signals.
- L2: uninterrupted power return/ground reference except at defined high-current
  star connections.
- L3: protected battery/low-voltage distribution where needed; no quiet sense
  traces under relay coils or switching-current loops.
- L4: branch-current reinforcement, low-current signals and test points.

Request 2 oz outer copper. Do not route the 30 A trunk as an ordinary trace;
use a bolt-on busbar or a separately validated multi-layer copper path. Keep
15 A paths short and use large pours on both outer layers with dense via
stitching. Final width and temperature rise must be recalculated from actual
copper thickness, length, ambient temperature and enclosure airflow.

Provisional KiCad net classes:

| Net class | Examples | Starting rule |
| --- | --- | --- |
| `PACK_BUSBAR` | PACK+ trunk | No ordinary routed trace; busbar/stud implementation |
| `PWR_15A` | drive and Orin branches | Short pours, nominal 8 mm minimum equivalent width on each reinforced outer path; verify thermally |
| `PWR_10A` | arm paths | Short pours, nominal 5 mm minimum equivalent width on each reinforced outer path; verify thermally |
| `PWR_5A` | USB and logic-converter feeds | 3 mm starting width |
| `COIL_2A` | relay coils and displays | 1 mm starting width |
| `LOGIC` | I2C, feedback and LEDs | 0.25 mm width, 0.20 mm clearance |
| `KELVIN` | INA226 IN+/IN- pairs | 0.25 mm matched pair, tightly coupled, symmetric RC filtering, no shared load-current copper |

Use at least 0.5 mm clearance around unfused battery and actuator-power nets,
even though 14.6 V does not require large creepage. This improves fabrication,
contamination and service margin. Add copper keep-outs around mounting hardware
and fuse extraction paths.

## 7. Routing Order

1. Lock the board outline, mounting holes, connector edges and fuse access.
2. Route/define the external busbar and return-star geometry.
3. Route each fuse-to-output high-current branch independently.
4. Route relay-coil loops and flyback/suppression locally.
5. Route pack and arm Kelvin pairs directly to the INA226 filters.
6. Route I2C and feedback signals over a continuous reference plane.
7. Add LED/display wiring, test points and optional inhibit lines.
8. Add power/ground pours and stitching vias; inspect every unintended neck-down.
9. Run ERC and DRC, then review fuse/contact/connector ratings and fault states
   before generating Gerbers.

## 8. Required KiCad Fields and Labels

Add these custom fields to protection and connector symbols:

- `MFR`, `MPN`, `V_RATED`, `I_CONT`, `I_FUSE`, `WIRE_MIN`, `MATING_PART`,
  `SAFETY_FUNCTION`, `POPULATE_REV_A`, and `VALIDATION_STATUS`.

Silkscreen each fuse as `F# - FUNCTION - RATING`, label all external voltage
and polarity pins, mark contactor-coil polarity, and label the board revision.
Put pack and arm monitor I2C addresses next to their address straps.

## 9. Before Starting the KiCad Project

Obtain or decide:

1. Available PCB envelope and mounting-hole coordinates from the AMR CAD.
2. Main switch, XT60 and MIDI fuse-holder part numbers.
3. Drive and arm PCB-relay coil voltage, contact rating, auxiliary-feedback
   method and footprint.
4. Existing wire gauges and harness lengths.
5. XL4016E1 and LM2596S dimensions, mounting holes, airflow and terminal style.
6. Orin carrier identity and selected converter.
7. Panel switch/display/LED connector families.

The schematic may begin with explicit `TBD-PART` connectors and relays, but
footprint placement and board-outline freeze must wait for these mechanical
facts.
