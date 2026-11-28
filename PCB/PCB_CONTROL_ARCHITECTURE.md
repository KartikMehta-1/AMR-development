# PCB control architecture - clean panel and UI motion permission

## 2026-10-13 approved converter packaging change

Kartik approved direct PCB-A mounting of the selected Orin TDK i1C module and
USB TI TPSM63610 module with their local support parts. Their converter
daughtercards and input/output harness interfaces are no longer the intended
final assembly. Separate converter schematic pages still belong to ONE PCB-A.
The arm MOD1 assembly, inter-board panel/controller connectors and safety
controls are unchanged. F6 -> Orin conversion -> RSH3 -> carrier and
F8 -> USB conversion -> U9 -> RSH4 -> hub remain the protected current paths.
No separate USB OV/startup proposal or motion-control change is included.
[Implementation status and checks](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
distinguish the approved architecture from applied schematic/board work.

Updated: 2026-10-08. Approved architecture intent; PCB-A power-control migration
drawn and source-checked, not fabrication-ready or safety-validated.
This document supersedes earlier physical Drive/Arm Enable/Disable requirements.
Sheets 03/04 now feed each relay gate resistor from its emergency-return supply.
K4/K6 auxiliary self-hold contacts and physical start nets are removed.
Sheet 07 marks J9.5/.8 no-connect; the root removes their four sheet pins and
ten connecting wire segments. STM reset pass-through J8.12/.13 to J10.31/.32
is retained. Sheet 07 now includes a provisional auxiliary-status window,
supply supervisor, optical receiver and independent panel LED sinks; final
source checks are recorded in the build log. PCB-B/C endpoint components and
hardware qualification remain unbuilt. Active firmware
and Orin software are unchanged and their implementation is deferred until
board design; the revised architecture must not be operated with unchanged software.

## 1. Physical controls and ownership

2026-10-10 source selection: off-board IDEC XW1E-BV412MR assembly
with two NC and one NO is recorded in [the selection register](PCB_A_ESTOP_SELECTION.md)
and native root/Sheets03/04/07 notes. Logical interfaces and circuit behavior are
unchanged. R63/remote EOL now470ohm; U11A30/U13 improve static status margins.
Low-voltage contact reliability, full brownout/temperature and interruption
remain HOLD. [Component closure](PCB_A_COMPONENT_CLOSURE.md) supersedes old
parts. Existing STM boots enabled; unchanged firmware cannot operate this design.

| Control | Owner/path | Meaning |
| --- | --- | --- |
| Main ON/OFF | PCB-C contact -> PCB-A master driver/relay | Maintained hardware power command, independent of software; not graceful shutdown or a guaranteed service isolator |
| Emergency mushroom | PCB-C positive-opening contacts -> PCB-A actuator stop circuits | Independent interruption of drive/arm actuator power; compute, STM, UI and USB remain supplied while main is ON |
| STM Reset | PCB-C recessed momentary contact -> qualified PCB-B reset interface | Service MCU restart, not fault clear, motion disable or independent STM power switching |
| Orin Power | PCB-C momentary contact -> qualified carrier interface | Graceful shutdown/wake request; supply remains available until main OFF; exact carrier behaviour TBD |

Target: four physical controls plus display and independent status indicators.
No physical Drive/Arm Enable/Disable or USB-service switches. User approved
automatic actuator-power restoration after emergency release, while motion
permission remains latched OFF in STM for drive and Orin for arm. No separate
manual power-rearm control is included in this design baseline. This decision
does not qualify an ordinary touchscreen as a safety controller or release a
switch/contact model or safety performance level; final risk assessment can
still require changes before fabrication or operation.

PCB-A retains power conversion, fuses, master/actuator switching, monitoring and
independent stopping. PCB-B retains Nucleo, MDD20A interfaces, motor-current
sensors, telemetry and display communication. PCB-C contains panel interconnects,
controls, display and LEDs, not actuator load current or relay coils.

## 2. Motion permission is not actuator power

| UI action | Drive behaviour | Arm behaviour |
| --- | --- | --- |
| Enable | Permit fresh valid motion commands after checks | Permit fresh valid trajectories after checks |
| Disable | Stop motion, cancel previous commands and reject new ones; driver supply stays on | Stop trajectory execution and hold position with servo torque enabled; servo supply stays on |

UI Disable is an operational stop, not emergency stop or maintenance isolation.
Define and validate stop deceleration, completion acknowledgement and fault
fallback. Do not implement Disable merely by ceasing command publication.
Do not map Arm Disable to free-servos/torque-off or to the PCB-A power inhibit.
Holding torque is not a guarantee against falling on loss of power or overload.

Display requests pass through PCB-A to STM on PCB-B. STM owns local drive
permission. Arm execution permission/cancellation must be enforced by the Orin
arm controller through its existing guarded execution path; STM alone cannot
cancel a SO-101 trajectory. Interface messages, acknowledgements, freshness,
timeouts and reconnect behaviour are still to be specified. Do not introduce
raw PWM, wheel-command or unguarded joint-command shortcuts.

Display power-present, motion-permitted, moving, fault and unknown/stale as
distinct states. Rail LEDs indicate supply presence, not permission to move.

## 3. Emergency status and restart contract

The mushroom has two independent purposes:

- Hardwired contacts operate the actuator-power stop circuits without waiting
  for STM, Orin, display or any communications link.
- A separate suitable auxiliary NO contact and remote470ohm1% EOL on PCB-C feed
  the provisional PCB-A window/supervisor circuit. J10.19 ESTOP_STATUS_N is
  HIGH only for a valid released loop; LOW denotes pressed/invalid/unavailable.
  The optical receiver uses PCB-B local 3.3V via J10.39, never PCB-A LOGIC_3V3.
  PCB-B must fit a local 2.2k input pull-down for disconnected-wire LOW despite
  the existing PB10 firmware pull-up. B/C endpoint circuits, contact minimum
  current, ESD/EMC, CTR/temperature and swept-supply behavior remain unqualified.
  Never connect a battery-level coil loop directly to GPIO.

An auxiliary contact indicates mushroom position, not proof of open power
contacts. Contact monitoring/rail feedback and welded-contact response remain
separate design decisions. Two NC contacts serving two branches are not a
redundant monitored safety system. A simple NO-to-ground status input with a
pull-up cannot distinguish a broken wire from an unpressed mushroom.

The draft window circuit does distinguish auxiliary cable open/short from the
released EOL resistance. It does not diagnose every stuck auxiliary contact or
welded actuator relay. Its supervisor gates nominal supply validity; do not
claim guaranteed fail-low over the entire brownout range without component-
corner analysis and supervised swept-rail validation. PACK_NEG remains shared:
the optical receiver separates supply domains, not certified galvanic isolation.

| Event | Required motion-permission behaviour | Power/control qualification still needed |
| --- | --- | --- |
| Main ON / controller boot | Both disabled; discard old commands | Actuator power-up sequencing and servo startup behaviour |
| UI Enable | Fresh request, valid conditions, no old mission/trajectory resume | Controller acknowledgement before showing enabled |
| UI Disable | Stop selected subsystem, reject new motion; other subsystem unchanged unless a coordinated task requires stopping both | Defined stop/hold profile and confirmation |
| Emergency pressed | Drive permission cleared/latched in STM; Orin cancels arm execution and clears/latches arm permission; UI reports emergency | Independent hardware power interruption; arm/load fall risk |
| Emergency released | Neither motion permission automatically restored; fresh UI Enable required at the owning controller | Power restores automatically with valid supply and power inhibits LOW; user confirms no SO-101 movement from power restoration alone, commissioning power-cycle verification retained |
| Fault clear | Clear only through owning guarded recovery; remain motion-disabled | Fault cause removed, valid state; reset is not Enable |
| STM reset/brownout/loss | No permission restoration on recovery; missing controller state cannot permit new motion | Hardware controller-loss interlock and arm-owner timeout/fallback |
| UI/STM/Orin link loss or restart | Reject stale/replayed Enable; reconnect synchronizes actual state, not saved UI toggle state | Running-motion stop/fallback policy and bounded timeout TBD; do not blindly cut arm power |

Power removal may cause an arm/load to fall and a base to coast. Stop category,
mechanical restraint/braking and safe load-support requirements require risk
assessment. Neither software latching nor an external watchdog alone proves a
safe system. Emergency release must not cause unexpected motion, including
servo startup movement that occurs without a new host trajectory.

## 4. Implemented PCB-A migration and remaining gaps (2026-10-08)

- Sheets 03/04: emergency return supplies both coil and MOSFET gate-feed
  resistor, with no physical NO start or self-hold. J9 feed/return loops on
  PCB-C must contain the mushroom NC contacts, not former Disable buttons.
  Main ON with released emergency energizes actuator relays if inhibits are LOW.
- Q3/Q5 active-high power inhibits default inactive with gate pull-downs; loss
  of STM does not assert them, so actuator power can remain available. They
  are retained explicit power-removal inputs, NOT UI motion-permission signals
  or a completed controller-loss interlock. Reset/boot PWM conditioning and
  running-motion loss-of-controller response still require PCB-B/software design.
- Active STM firmware reads PB10 and latches an emergency fault, but main.c
  initializes enable_cmd=true and control_state.c can clear a fault and enable
  from an already-asserted command in the same update. Fresh-enable/startup
  behaviour needs implementation and tests; no firmware change is made here.
- Arm status propagation, cancellation acknowledgement and stale-link handling
  require STM/Orin integration. A best-effort status message is not the hardware
  stop path and cannot be the only prevention of unsafe power restoration.
- STM reset conditioning, emergency-status electrical qualification and exact
  Orin shutdown/wake interface remain open. PCB-A reset and floating DNP Orin
  contact pass-throughs are not completed endpoint interfaces.
- Panel main/drive/arm LEDs report rail presence through separate PCB-A sinks,
  not motion permission. The E-stop lamp reports invalid auxiliary/supply state
  only while protected panel power is available. The fault lamp is request-only;
  a missing-controller watchdog is not implemented. PCB-C owns one provisional
  470-ohm limiter per common-anode bare LED; J8.11 is protected lamp supply.
- USB remains normally ON; an STM reset returns an intentionally OFF hub ON,
  subject to supply/protection state. This earlier agreed policy is unchanged.
  It must not restore motion permission after devices re-enumerate.

## 5. Update the existing design, do not restart

Preserve PCB-A project, references and seven-sheet split. Keep pack entry,
branch fuses, converters, shunts/INA226s, protected logic/panel/USB supplies,
power connectors and voltage measurement. Ratings remain provisional.

1. Completed: automatic power-return topology in Sheets 03/04, removal of
   physical start interfaces from Sheet 07/root, and updated circuit text.
   Source assertions confirm the two intended feed changes, synchronized
   hierarchy. The original migration checkpoint had 24 pre-existing ERC findings;
   subsequent source cleanup now exports 195 components / 135 named nets and
   zero ERC findings (2026-10-09). ERC is not hardware/safety qualification.
2. Next: qualify the drawn emergency auxiliary status, PCB-B reset/PWM boot conditioning,
   controller-loss/Orin timeout fallback, and exact Orin shutdown/wake interface.
   No automatic arm-power cutoff on controller loss is implied by this migration.
3. Build/reconcile both ends of the PCB-C/PCB-B harness against connector P4.
   J9.5/.8 remain unused; do not reuse former battery-level pins as GPIO.
4. Review Sheet 01 master control, Sheet 06 protected supplies/reset backfeed,
   and Sheet 05 status semantics; do not redraw unaffected circuits.
5. After board design, implement separately requested firmware/UI/Orin changes with tests for
   startup, stale commands, clear-vs-enable separation and loss/reconnect.
6. Full-root ERC/netlist and connector continuity review, then component/thermal
   qualification and PCB placement/routing. Source-only checks are not hardware
   approval. Retain a supervised arm power-cycle/no-unintended-motion check
   and loss/reconnect tests before commissioning; no hardware check was run.

See [connector plan](PCB_A_CONNECTOR_PLAN.md),
[panel plan](PCB_C_OPERATOR_PANEL_PLAN.md) and
[build log](PCB_A_KICAD_BUILD_LOG.md).
