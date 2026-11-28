# PCB-C Operator Panel - Revision A Plan

Updated: 2026-10-10. Status: planning baseline only; no PCB-C schematic, footprint,
layout or hardware validation exists yet. Plan PCB-C now; finalize its size and
build after the display, controls and enclosure arrangement justify the layout.

The [control architecture](PCB_CONTROL_ARCHITECTURE.md) governs motion permission,
emergency recovery and unresolved safety gates. It supersedes physical
Drive/Arm Enable/Disable controls. PCB-C and firmware remain unimplemented;
PCB-A now has reset-contact pass-through, automatic actuator-power return,
provisional auxiliary-status conditioning and separate panel LED sinks.
Physical start/self-hold paths are removed; J9.5/.8 are no-connect.
PCB-C contacts and safety interfaces still need component and harness qualification.

## 1. Board responsibilities

| Board | Responsibilities |
| --- | --- |
| PCB-A | Battery/fuses, master and actuator switching, regulators, pack/arm/Orin/USB monitors, hardware status conditioning and panel LED drivers, autonomous logic/panel protection, protected electronic USB hub switch |
| PCB-B | Nucleo/STM, MDD20A interfaces, individual motor-current sensors, encoders and sensor I/O, telemetry aggregation, display communication and guarded requests |
| PCB-C | Panel-supported PCB-connected controls, visible status LEDs, replaceable display interface, local interconnections, appropriate decoupling/ESD and mechanical support |

Do not put robot load current, relay coils or converter power stages on PCB-C.
No extra panel MCU is assumed: prefer a display module with a suitable built-in
interface/controller. Any future panel controller must never own E-stop logic.

## 2. Decision register and controls

Confirmed design choices are requirements, not proof of implemented circuitry.

| Control | Count | Decision / electrical role |
| --- | ---: | --- |
| Main ON/OFF | 1 | Maintained, PCB-connected low-current command to PCB-A master relay; not a battery-current switch or guaranteed service isolator |
| Emergency mushroom | 1 | IDEC XW1E-BV412MR, latching/deliberate release, panel-supported2NC+1NO screw-terminal assembly. Independent NC loops and floating NO/EOL; physical/duty compatibility HOLD |
| Drive Enable / Disable | 0 physical | UI motion permission/stop only; driver supply remains available |
| Arm Enable / Disable | 0 physical | UI motion permission/stop-and-hold only; not servo power or torque-off |
| USB hub power | 0 physical | Guarded UI control only; protected switching circuit remains on PCB-A |
| STM Power request | 0 | Removed 2026-09-25; STM normally powered whenever main logic power is healthy |
| STM Reset | 1 | Recessed momentary service restart; qualified PCB-B reset interface TBD; not fault reset |
| Orin Power request | 1 | Momentary graceful OS shutdown/wake request; exact carrier interface still unqualified |
| Fault Reset | 0 physical | Confirmed UI action through existing guarded fault owners; no automatic enable |

Target four physical controls: main, mushroom, STM Reset and Orin Power.
No STM power button/latch/handshake remains. The approved baseline restores
actuator power automatically after mushroom release, not motion permission.
No separate power-rearm button is planned; final risk assessment remains required.
Choose contact materials and DC ratings for actual current, inductive
coil loading and minimum reliable switching current; a fuse value is not a
switch-contact rating. The IDEC assembly supersedes the earlier ABB candidate in
[the selection register](PCB_A_ESTOP_SELECTION.md); not a final released part.

## 3. PCB-connected does not mean supported only by solder joints

- Prefer PCB-terminal main and mushroom controls to remove individual terminal
  wires. Secure the mushroom through the enclosure panel using its specified
  fixing method; follow the manufacturer's panel-to-PCB geometry and assembly
  sequence. The enclosure and designed supports carry operating forces.
- Selected IDEC XW1E-BV412MR uses panel support, integral screw-terminal
  two NC and one NO contact, using short harnesses rather than
  direct PCB soldering. No PCB-C native circuit, footprint or mechanical release
  is implied; minimum-load/DC interruption and auxiliary compatibility remain HOLD.
- Locate PCB supports and keepouts using the actual actuator/contact drawings.
  Check board flex, tolerance stack, button travel, release clearance, access,
  vibration and replacement. Do not modify ordinary screw-terminal controls
  into homemade PCB-contact assemblies.
- Use purpose-designed positive-opening E-stop contacts, with the required
  mechanical latch and release behavior. Review contact-block separation and
  panel/board disconnection behavior. Two NC contacts for two actuator branches
  are not a redundant monitored safety system or a safety certification.
- Candidate for investigation only: Schlegel FRPVKOOIP is listed as a pull-release
  PCB-connected E-stop with 2 NC + 1 NO contacts. The NC contacts could serve
  drive/arm; the extra contact could provide conditioned E-stop indication.
  Verify its full datasheet, contact ratings, mounting, approvals and availability
  before selecting it or creating a footprint. Twist/pull release choice is open.
  [Manufacturer candidate](https://www.schlegel.biz/en/frpvkooip/frpvkooip)
- Other buttons/LEDs can be directly populated or use manufacturer-compatible
  PCB contact blocks. An illuminated button may replace a separate indicator
  only if its indication still reports the intended real state.

## 4. Operator-facing indicators

| Indicator | Meaning/source |
| --- | --- |
| Main power | Conditioned switched system-bus presence, not just main-switch position |
| Drive power present | Conditioned switched drive-rail presence; not motion permission or certified contact-integrity indication |
| Arm power present | Conditioned arm-rail presence; not proof of holding torque |
| E-stop active | Dedicated auxiliary contact with validated conditioning; position is not proof of open power contacts |
| Fault request | PCB-B FAULT_LED_REQ drives the draft lamp; it does not detect a missing controller. Show stale/unavailable controller state in the UI; any independent watchdog remains deferred |
| STM / Orin status | Optional extra indicators; distinguish supply present from alive/OS state and safe shutdown |

Keep small PCB-A rail/drive/arm service LEDs. Add properly designed panel LED
drivers/current limiting; do not parallel remote LEDs across existing LEDs.
Safety/rail indications must not depend on display firmware. LED color, voltage,
brightness and exact parts are open. Allocate each LED's resistor/driver once
and document its supply/return; don't double-limit or omit limiting by assumption.

### P4 circuit requirements for the future PCB-C schematic

The bounded PCB-A completion task uses common-anode bare indicator LEDs. J8.11
is the protected PANEL_5V_PROT lamp supply, NOT the old LED-ground reservation.
Each of the five lamps on PCB-C requires its own provisional 470-ohm series
resistor. Its cathode returns through the corresponding PCB-A sink on J8.6-10.
Do not omit these resistors, put lamps directly across the sink outputs, or
assume a pre-resistored industrial lamp is interchangeable. Select LEDs and
qualify brightness, current and resistor dissipation before release. Preserve
J8.2 panel power return and J8.5 display signal reference.

The separate mushroom auxiliary NO contact uses J8.17/.18. A470ohm,1% end-of-line
resistor must be placed across that contact ON PCB-C, at the remote end of the
cable. The closed NO contact shorts it when pressed. Do not install the EOL
across the connector on PCB-A: that would hide a disconnected cable. The
auxiliary contact/EOL must be a dedicated floating two-wire loop on PCB-C:
do not connect its J8.18 return to display/LED ground or J8.2/.5 on PCB-C.
That alternate return would hide a broken auxiliary-return conductor. The
return joins PACK_NEG only at its intended PCB-A endpoint. The
proposed PCB-A window circuit distinguishes released resistance from pressed/
short and open cable. It cannot prove that the main NC contacts opened, detect
every stuck auxiliary contact, or certify the emergency-stop system.

Contact selection must support the approximately 165-uA released sensing current
at nominal 3.3V; confirm minimum reliable switching current with the selected
manufacturer. NO/EOL wiring must be electrically separate from both battery-
level NC power-stop loops. All of these are unbuilt PCB-C requirements, not
proof of a completed panel. J8/J9 final parts, harness keying and ESD/EMC are
still qualification gates.

The existing LOGIC_5V budget reserves 0.50 A for the panel/display/link. It is
not a verified PCB-C rating and does not automatically cover all extra lamps.
Itemize display, link, LED and protection consumption by actual rail, revise
the budget if necessary, and avoid double-counting battery-fed safety indicators.

## 5. Interfaces and hardwired safety

Confirmed: the display/UI has one connection to PCB-A, with display data passed
through PCB-A to STM on PCB-B. No separate display cable to PCB-B is required.
Physical layer, voltage, pin count and display module are TBD.

Current provisional split, using PCB-A reference names (PCB-C refs unassigned):

- J8 PANEL_UI: protected panel power/return, display data/reference, LED outputs
  and any approved low-current power-request inputs. Existing 20-position
  reservation is not a frozen pinout.
- J9 PANEL_SAFETY_SWITCHES: main command and hardwired mushroom NC contacts.
  Former Drive/Arm Enable pins 5/8 are now disconnected and marked no-connect.
  Auxiliary status contact/EOL is separately allocated on J8; do not silently reuse
  former battery-level pins. Safety circuits carry protected battery-level control
  voltage; they must never be mistaken for STM GPIO or display power.
- J10 on PCB-A is now `PCB_B_POWER_CONTROL`: former J5 protected logic power
  and dedicated load return plus controller signals, display pass-through and
  proposed hub/shutdown interfaces. Retire separate J5; keep J2 drive power.
  Reconcile capacity/contact ratings before assigning the combined pinout.

One combined connector for the ENTIRE panel has not been approved. It is an
open alternative to J8 plus J9, requiring pin count, voltage-domain separation,
locking/keying, mating sequence and disconnect fault review. PCB-C does not
itself settle that choice. Do not use a generic signal header by default.

Drive chain intent: fused safety control feed -> mushroom drive NC -> PCB-A
actuator-power control. Arm chain mirrors it independently. Sheets 03/04 now
feed each gate resistor and coil directly from its returned supply; no self-hold.
Main command comes from the separately fused feed upstream of the master relay,
so the main switch works while all downstream logic/display power is absent.
No safety contact passes through an MCU, display software or I/O expander.

Mushroom operation interrupts both actuator feeds; compute/logic/USB stay on.
UI Disable stops motion without removing supply; Arm Disable retains holding
torque. Release/recovery must not restore prior motion permissions or commands.
Automatic power return is approved. User confirms SO-101 power-up alone causes
no movement; retain commissioning verification. Controller-failure fallback remains open.
Emergency power removal still risks dropped loads; software holding is not
mechanical protection. See the control architecture event table.

## 6. Simplified shutdown baseline (2026-09-25) and remaining interface design

Detailed proposal is in [PCB_A_CONNECTOR_PLAN.md](PCB_A_CONNECTOR_PLAN.md).

- STM remains normally powered with main power through autonomous protection.
  No STM power button, power latch, shutdown request/ack or independent power-off.
  Add the recessed service Reset button; draft P4 passes J8.12/.13 through
  J10.31/.32 for a contact pair to qualified PCB-B conditioning. Retain J10.33
  STM_ALIVE reservation for reset/brownout/disconnect safety review. No NRST
  robot-disable substitute. Backfeed and safe loss-of-controller behavior remain
  design gates even without intentional STM switching.
- Orin button: coordinated safe stop then Linux shutdown; keep converter
  supplied for Rev A until main OFF. Wake path must use the exact carrier's
  verified interface. No automatic supply cutoff or discrete handshake sequencer.
  Never treat heartbeat loss
  or a fixed timeout alone as shutdown completion.
- Fault Reset: confirmed UI request, underlying cause removed, valid recovery
  conditions and motion permissions disabled. Clear through the responsible STM/ROS/
  arm owner; do not bypass the safety supervisor or automatically re-enable.
- USB cycling: UI-only maintenance operation after safe stopped/disabled state.
  Verify hub upstream backfeed, re-enumeration and fresh readiness. No automatic
  motion recovery. USB is normally ON; STM reset returns a deliberately OFF hub
  ON under the agreed policy, subject to supply/protection state. Do not infer
  motion readiness from restored hub power.
- Panel supply is a separate normally-on protected branch; no software switch
  or dedicated power-good is required. Display behavior on STM failure remains
  a selection concern. Hardware LEDs retain independent paths. Derive ordinary
  display rail status from existing telemetry instead of new duplicate digital
  circuits; stale data means unknown, not enabled. E-stop remains independent.

## 7. KiCad and qualification sequence

1. Approve remaining shutdown/reset behavior and whole-panel connector scope.
2. Select display, main switch, E-stop/contact blocks, STM Reset, Orin Power
   and LEDs. Check ratings and 3D/mechanical drawings before footprints.
3. Mock up accessible panel positions, enclosure fixing and PCB-C standoffs;
   use this to freeze outline, connector access and switch-to-board spacing.
4. Create PCB-C project (not created yet), with functional groups for hardwired
   contacts, LED circuits, display/power/protection, and optional power requests.
   Assign its own references and link the approved PCB-A connector pinout.
5. Reconcile PCB-A Sheet 07/root and PCB-B pin budget; preserve separate supply
   domains and truthfully labeled status. Do not change current KiCad files
   until the user requests implementation and the editor is closed if needed.
6. ERC/DRC, manufacturer footprint/drawing checks and connector continuity
   review; calculate control/LED currents, voltage drop and power budget.
7. Plan separately supervised bench validation: correct switch action, safe
   panel disconnect, loss of display/STM power, stale/replayed UI Enable,
   emergency recovery, status truthfulness, backfeed, inrush and mechanics.
   Source-only document checks do not establish electrical or safety readiness.

## Related current plans

- [Requirements](AMR_PCB_DEVELOPMENT_REQUIREMENTS.md)
- [PCB-A connector and switch decisions](PCB_A_CONNECTOR_PLAN.md)
- [Power budget](PCB_A_DEVICE_POWER_BUDGET.md)
- [Build log](PCB_A_KICAD_BUILD_LOG.md)

Older dated build-log/project entries are history; this plan and the current
connector decision register govern panel planning. No rating or safety release
is implied by naming the three boards.
