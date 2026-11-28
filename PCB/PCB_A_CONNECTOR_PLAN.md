# PCB-A Sheet 07 connector placement plan

## 2026-11-02 J8/J10 right-angle migration saved

Canonical schematic AND PCB now use J8 CONNFLY DS1013-20RSIB-B-0 and
J10 DS1013-40RSIB-B-0, right-angle keyed 2.54 mm IDC headers. New local
horizontal footprints and provisional KEYTOP models preserve all 60 complete
pad records, pin nets and current anchors. At the retained 180-degree rotation,
mating faces global +Y, outward from the bottom edge, parallel to PCB like J9.
The body intentionally overhangs that edge by about 6.94 mm; allow additional
space for the socket, ribbon bend, strain relief and withdrawal.

MPN fields, selection/assembly notes and the visible Sheet07 explanation are
updated. Matched DS1016-20MA2BB / -40MA2BB cable sockets remain intended;
PROJECT_DEFINED pad numbering is retained, not asserted as factory/ribbon
numbering. Physical key/continuity, sample fit, seating and warm cable current
qualification remain HOLD. KEYTOP is photo-supported for 20 contacts and a
family inference for 40 contacts. Root ERC0/0; no new DRC records; placement,
board settings and test-point exclusions preserved. Earlier vertical-connector
entries below are historical and superseded here.
[Completion and evidence](_connector_right_angle_20261102/status.md).

## 2026-11-01 common fixed terminals for J3/J4/J6

Kartik approved J2 Wurth691218410002 (7.62mm) and the SAME
Wurth691137710002 (5.00mm) for J3 arm, J4 Orin and J6 USB. J3/J4
schematic assignments/MPNs and saved PCB footprints are synchronized.
Native F8 migration,609logicalpin/source-field parity and223placement
preservation passed. Ground zone refilled. J3's new body extends1mm past the
top edge at its retained anchor; correct this during component placement.
See [_connector_arm_standardization_20261101/status.md](_connector_arm_standardization_20261101/status.md).
All four output connectors use pin1 positive, pin2 PACK_NEG, with no mating
plug. J3=7.5V arm, J4=protected battery for Orin carrier, J6=protected5V USB:
label destination and voltage clearly; identical hardware does not make rails
interchangeable. Prior J3 Micro-Fit and J4 XT30 mate/polarity requirements are
superseded by fixed-terminal wiring. Other connectors and F1 are unchanged.
Small-terminal 3D models, physical fit, wire/torque, vibration and hot-current
qualification remain pending. Source selection does not authorize release.

## 2026-11-01 fixed power terminal selection

Canonical schematic assignments now use J2 Wurth691218410002 (fixed2way,
7.62mm,30A catalog class), J6 Wurth691137710002 (fixed2way,5mm), and TWO
691137710002 blocks for MOD1. No mating plugs for these connections. PCB
artwork transfer is pending the native F8 exception; schematic assignment is
not proof that the PCB footprint has changed. See
[_terminal_simplification_20261101/status.md](_terminal_simplification_20261101/status.md).

All logical pins/nets are retained. J1 battery, J3 arm, J4 Orin and J8/J9/J10
panel/control/safety interfaces remain unchanged. F1's external fuse loop is
retained for a separate direct-holder selection. MOD1 terminal quantity is TWO
per schematic row; its footprint does not define REES52 module mounts. Provide
wire strain relief, screwdriver/wire-entry access and installed-height clearance
(J2 body21.5mm; small blocks11.5mm). Ratings, wire/fuse coordination and hot
assembled performance remain qualification tasks. Historical connector and mate
claims below are superseded only for J2/J6/MOD1 by this entry.

## 2026-10-31 economical connector review

**Applied in canonical schematic:** J8 is now DS1013-20SSIB1-B-0 and J10
DS1013-40SSIB1-B-0. All logical pins/nets/UUIDs retained; `idc-graph-review.json`
passes. Project-defined physical grid and new DS1016 mating harness requirements
are recorded in the [pin-map register](PCB_A_PHYSICAL_PIN_MAPS.md).
PCB footprint transfer is pending; do not reuse existing Molex cables.

The authorized cost migration includes ordinary power and signal connector
cost reduction. Converter components stay directly on PCB-A; no daughtercard
harness is reintroduced. F1's special two-positive-node external fuse loop
remains unchanged.

The [current connector evidence](_cost_migration_20261030/connector-closure-20261031.md)
verifies exact CONNFLY DS1013 straight-THT20/40-position geometry and matching
IDC family, but the maker drawing has no physical contact numbering. Any
substitution must explicitly define the project's PCB-top-view contact grid,
key slot, matching IDC harness views and continuity test. It is a new harness
assignment, not a proven drop-in replacement for the existing Molex assembly.
J8/J10 logical signal allocations must remain intact.

AMASS XT60PW/XT30PW female power-contact polarity versus solder tails remains
unproven in inspected drawings/photos; older and newer mounting dimensions
also differ. Retain current power connector assignments until that exact
variant/revision is mapped. Do not mix old drills with a new connector body
or silently map a powered contact from a generic library pad number.

Native component status belongs in the [migration checkpoint](_cost_migration_20261030/native-progress.md);
this review does not itself change any KiCad connector or release a harness.

## Current converter interface decision —2026-10-13

Kartik approved mounting Orin and USB converter components directly on PCB-A.
The MOD2/MOD3 adapter input/output headers and corresponding daughtercard
headers/mates/harnesses are not part of the intended final PCB-A assembly.
Their input/output nodes become copper connections to the same fused rails
and downstream shunt/protection circuits. J4 Orin output and J6 hub output
remain real external connectors; J8/J9/J10 allocations are unchanged.
MOD1's supported arm regulator interface remains. H05–H08 converter harness
codes are retired from the final harness plan; H01–H04 and all other remaining
connector qualification still apply. See the [integration task](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
for actual applied source/board status. Earlier dated converter-boundary notes
below are superseded for physical packaging, not for protection or current limits.

2026-10-13: The new [USB daughtercard](AMR_USB_Converter/README.md) uses two
1720796 six-leg/two-potential headers;1777833 mates and coded supported harness
are separate assembly items. J1 input comes from PCB-A F8; J2 raw output returns
to PCB-A U9, then RSH4/J6/hub. No bypass/direct-hub output or extra MOD3 signal
pin. No J8/J9/J10 allocation changed. Same-family wrong-mate, polarity, fit and
hot-current gates remain HOLD; nominal placement is not a released harness.

Current isolated [USB protection RevB proposal](_usb_margin_20261013/OV_Revision_B/README.md)
does not change any connector pin, power boundary or OFF_REQ polarity. J10.27
remains active-high USB_HUB_OFF_REQ; J10.28 fault feedback and F8→U9→RSH4→J6
remain unchanged. Normal-ON/return-ON intent is conditional on valid supplies
and no latched U9 fault, not a certified startup/backfeed guarantee.
The new detail is not installed alongside the old Q6 control circuit.

2026-10-12: PCB-A MOD2 now has four power-interface nodes only; raw enable/trim
belongs to its supported daughtercard. No J8/J9/J10 allocation changed.
[Power-harness coding draft](PCB_A_HARNESS_CODING_PLAN.md) identifies eight
same-family interfaces and a real coding-accessory candidate, without claiming
verified code positions or closing the wrong-mate/current qualification gates.

## Main-fuse interface outside Sheet07 (2026-10-10)

Sheet01 F1 now represents the external-fuse-loop interface on PCB-A:
Phoenix1720796 six-leg/two-potential header with1777833 mating plug. Pin1
RAW+ goes to external0498030.M fuse/04980900ZXT holder; pin2 FUSED+ returns.
BOTH conductors are positive; neither is PACK_NEG. The supported external
holder and its lugs/harness/hardware are NOT PCB solder lands. No jumper or
hot-plugging. Same-family J2/MOD plugs create a cross-mating hazard: positive-loop
coding/keying, shielding, strain relief and hot current are required before
harness/fabrication release. Panel J8/J9/J10 pin allocations are unchanged.

## 2026-10-10 current component implementation

See [component closure](PCB_A_COMPONENT_CLOSURE.md): IDEC XW1E-BV412MR
supersedes ABB; panel-supported integral2NC+1NO screw-terminal assembly.
J1/J3/J6/J9 native draft packages assigned; mate/polarity/harness gates remain.
J9.3/.4 drive and J9.6/.7 arm loops and floating J8.17/.18 auxiliary/EOL remain
unchanged. No PCB-A BOM addition or physical cavity reassignment. All contact
minimum-load, DC interruption, auxiliary compatibility and harness release HOLD;
R63/remote EOL now470ohm, U11A30/U13 buffer drawn. ClosedNO about7mA;
openNO sees only half the rail, so minimum-load reliability remains HOLD.

## Physical-part sourcing progress (2026-10-09)

2026-10-10 approved clarification: K3/K5 use the same ACP331 relay model as
TWO separate relays. This does not merge power connectors: retain J2 Phoenix
drive and J3 Micro-Fit arm families, mechanically different to avoid connecting
battery-voltage drive power to the7.5V arm. Exact assembly ratings, physical
numbering and harness release remain held. P4 pin allocations do not change.
See [common relay update](PCB_A_COMMON_RELAY_UPDATE.md).

The follow-up [physical pin-map register](PCB_A_PHYSICAL_PIN_MAPS.md) records
exact relay maps and inspected connector-footprint candidates. J9 must use the
5569-08A2 PEG variant, not flange A1. The library's sequential-row numbering
is not permission to reorder P4 nets; exact manufacturer and both-end cavity
views remain held where inspectable drawings were unavailable. No native
connector assignment or harness release was made.

See [India parts selection register](PCB_A_INDIA_PARTS_SELECTION.md) for proposed
complete header/housing/contact assemblies. J8 retains20 positions, J10 retains40;
no P4 logical position was reassigned and no native connector was replaced.
Candidate C-Grid III shrouded logic connectors remain separate from Mini-Fit Jr
J9 battery-level loops. Exact physical cavity/PCB-pad numbering is a pending
drawing check, not automatically the generic odd/even numbering. J2's proposed
Phoenix header has three solder pins per potential, six total. Complete mates,
tooling, minimum-load/current derating and India small-quantity sourcing remain
open. J4/J11 remain exact-Orin-carrier dependent; J7 stays DNP and J5 retired.

The believed five-wire battery auxiliary connection is reserved for later
identification/protected monitoring, not routed onto J8/J9/J10 or assigned a new
physical pinout. It may expose raw cell taps rather than BMS communications.
No direct STM/INA226 connection or battery connector mate is authorized.

## Current P4 completion contracts (2026-10-08)

The bounded circuits below are drawn and source-verified. Final XML preservation,
hierarchy and visual checks passed; full-root ERC has zero findings. Results are
recorded in `PCB_A_KICAD_BUILD_LOG.md` and
`../docs/agentic/work/pcb-a-sheet-completion-20261008.md`. These remain provisional
interface requirements, not a released harness or qualified safety circuit. This
section supersedes conflicting P3 reservations/history below.

| Interface | P4 contract / qualification |
| --- | --- |
| J8.1/.2 | Protected panel 5V and PACK_NEG; display selection and demand still TBD |
| J8.3/.4/.5 | Display-data pass-through to J10.23/.24 plus PACK_NEG reference; physical layer/endpoints still TBD |
| J8.6-.10 | MAIN/DRIVE/ARM/ESTOP/FAULT open-collector LED sinks. Common anode and a separate provisional 470-ohm series resistor for every bare LED belong on PCB-C |
| J8.11 | PANEL_5V_PROT lamp supply; replaces the old unwired LED-return reservation. It is NOT ground |
| J8.12/.13 | Floating STM reset contact pair to J10.31/.32; PCB-B reset conditioning/NRST mapping still TBD |
| J8.15/.16 -> J11.1/.2 | Floating DNP momentary Orin contact boundary only; exact carrier pins and graceful shutdown/wake behavior unqualified |
| J8.17/.18 | Separate floating auxiliary NO plus remote470ohm1% EOL across contact on PCB-C. Released midpoint, pressed/short LOW, open cable HIGH; not battery-level loops. Low-level reliability HOLD |
| J10.19 | ESTOP_STATUS_N, HIGH only for a valid released auxiliary loop and qualified PCB-A monitoring supply; LOW is pressed/invalid/unavailable |
| J10.26 | Active-high FAULT_LED_REQ, request-only fault lamp; does not implement a missing-controller watchdog |
| J10.27/.28 | Existing USB_HUB_OFF_REQ and USB_HUB_FAULT_N. PCB-B local 3.3V fault pull-up required; normally ON, return ON after STM reset |
| J10.39 | B_LOCAL3V3_RX_BIAS: PCB-B local 3.3V for the optical receiver only. Never tie it to PCB-A LOGIC_3V3 |
| J10.29/.33-.37/.40 | Deferred optional PGOOD/health/Orin interfaces or spare positions, intentional unused endpoints. Detached notes do not provide circuits |
| J7.1 | DNP auxiliary output remains unimplemented, not a protected supply alias |

PCB-B must fit a 2.2k receiver pull-down locally at the J10.19/PB10 input.
This is required for a disconnected input to remain LOW even with the existing
firmware pull-up; it is not a populated PCB-A component. Retain fresh UI motion
permissions after emergency release/reset. PACK_NEG is shared, so the optical
interface separates supply domains but does not establish galvanic safety
isolation. Logic thresholds, CTR/temperature, rail ramp/brownout, ESD/EMC and
both endpoint schematics need qualification before connection.

The EOL circuit diagnoses auxiliary cable open/short; it cannot detect all stuck
auxiliary contacts or prove that the two NC power contacts/relays opened. No
certified safety performance is claimed. Hardwired J9 loops are unchanged.
PCB-C must keep the auxiliary pair/contact/EOL floating from its display/LED
ground: no local J8.18-to-J8.2/.5 tie. Otherwise a broken auxiliary-return wire
can be bypassed through another ground conductor and appear healthy. The pair
joins the shared return only at the intended PCB-A endpoint.

## Historical P3 migration baseline (superseded by P4 above)

Updated: 2026-10-08. Status at that checkpoint: draft P3 logical interfaces, not a released harness
pinout. KiCad migration on 2026-10-08: reset pass-through retained, relay self-hold
contacts K4/K6 and physical start nets removed, J9.5/.8 marked no-connect,
and matching root pins/wires removed. Automatic power return after emergency
release is approved; UI motion permissions remain separate. Emergency auxiliary
sensing and firmware/Orin permission handling are not implemented.
Apply the [control architecture](PCB_CONTROL_ARCHITECTURE.md) before older
cleanup instructions. UI Enable/Disable is motion permission, not power switching.

## Draft P3 migration status - not a released hardware harness

| Interface | Planned change | Implementation guard |
| --- | --- | --- |
| J9.1/.2 | Keep main control loop | Hardware independent of software |
| J9.3/.4 and .6/.7 | Separate mushroom NC feed/return loops; no physical Disable contacts in PCB-C target | Sheets 03/04 now energize directly from returned supply; automatic power return, not motion Enable |
| J9.5/.8 | Former physical start nets removed; positions reserved with no-connect markers | Also removed from children/root; do not repurpose as GPIO or bridge these pins |
| J8.12/.13 -> J10.31/.32 | STM_RESET_CONTACT_A/B pair connected on Sheet 07 | PCB-A pass-through only; PCB-B reset conditioning remains TBD; no direct NRST/GND assigned |
| J8.17/.18 | Proposed ESTOP_AUX_A/B separate mushroom status contact pair | Low-current sensing loop with conditioning on PCB-A; contact choice and open-wire detection TBD |
| J10.19 | Keep conditioned ESTOP_STATUS_N reservation | Protected PCB-B-compatible logic; verify polarity and disconnect behaviour against PB10 firmware |
| J8.3/.4 -> J10.23/.24 | Keep display-data path | UI drive/arm requests are messages, not new relay-control wires; physical layer/protocol TBD |
| J10.17/.18 | Retain DRIVE_INHIBIT_HI / ARM_INHIBIT_HI as explicit power-removal inputs | NOT UI motion Enable/Disable; default LOW does not provide a controller-loss interlock |
| J10.33 | Keep STM_ALIVE reservation | Watchdog/controller-loss design pending; a heartbeat is not a safety interlock |
| J8.15/.16 and J11 | Keep Orin button contact reservations | Verify carrier shutdown/wake interface before wiring |

All newly allocated pairs are provisional local labels on Sheet 07. No root
hierarchical label is needed for a pure connector-to-connector pass-through.
If conditioning moves to another sheet, define hierarchical ports at that time.
Four no-connect markers on the reset-pair pins were removed when the pass-through
was wired. J8.17/.18 emergency auxiliary positions remain no-connect, with text
reservations only, until the sensing circuit is designed. No generic shared SPARE nets.
Do not assume either side of a dry-contact pair is PACK_NEG, NRST, 3.3 V or
battery voltage. Validate both ends, harness keys and powered-off backfeed.

No additional physical Drive/Arm buttons or power-request pins are needed for
UI motion controls. Arm permission must reach the Orin execution owner via a
specified controller interface; a screen-state change is not acknowledgement.

## Agreed USB power control and open switch decisions (2026-09-24)

### Approved PCB-B connector consolidation

Merge the former J5 logic-power function into J10, renamed
`PCB_B_POWER_CONTROL`. Keep J2 separate for high-current drive power. Retire
J5 in the next schematic revision without renumbering other connectors.
This consolidation is present in the saved schematic; contact ratings and
the physical connector/harness selection remain provisional.

J10 must include dedicated `PCB_B_5V_PROT` supply and `PACK_NEG` load-return
contacts, plus separate signal-reference contacts. These returns share ground
electrically; layout/wiring must manage current paths rather than pretending
they are isolated grounds. Preserve autonomous protection upstream of J10;
independent STM switching is removed.

Select a keyed, locking connector and wires with suitable current capacity,
voltage drop and thermal derating. The existing 40-pin generic symbol is NOT
the final selection. Reconcile power contacts, USB control/feedback, optional
shutdown handshakes and spare capacity before assigning the final pin count.
Do not parallel contacts merely by adding their nominal ratings. Review
unpowered-board signal backfeed; default to power-off mating/unmating, not
hot-plug operation. Do not assign new power nets to occupied signal positions.
Temporary numbers are retained in draft P3 below; final release remains pending.

Panel implementation now has a dedicated
[PCB-C plan](PCB_C_OPERATOR_PANEL_PLAN.md). Prefer purpose-designed PCB-terminal
main and mushroom controls electrically connected to PCB-C and mechanically
supported by the enclosure. Exact parts/footprints remain unselected. PCB-C
is planned, not yet drawn; shutdown/reset proposals and the whole-panel
connector choice below remain open.

This section includes older dated planning decisions; the migration status at
the top governs the current schematic. PCB-B GPIO assignments and firmware
are unchanged. Do not freeze J8/J10 parts until interface qualification closes.

### Agreed USB hub power-control addition

- 2026-09-29 override for the earlier provisional polarity/default: user approved
  normally ON, returning ON after STM reset even if intentionally OFF beforehand,
  subject to valid supply/no latched protection fault. Rename J10.27's proposed
  USB_HUB_EN net to active-high USB_HUB_OFF_REQ in Sheet07/root/Sheet06;
  connector numbering is unchanged. Q6 pulls U9 EN/UVLO down only on an OFF
  request. See PCB_A_U9_USB_PROTECTION_WIRING.md for the full manual draft.
  The PCB-A Q6/R47 control and R49 fault feedback are drawn and connected through
  Sheet06/root/Sheet07; PCB-B implementation and hardware qualification remain
  pending. This is not live functionality.
  J10.28 USB_HUB_FAULT_N needs a PCB-B-local 3.3V pull-up (10k proposed).
  Do not pull this external feedback up to PCB-A LOGIC_3V3.
- PCB-A will provide a protected, electronically switchable high-side hub feed:
  `USB_5V -> protected load switch/eFuse -> HUB_5V_PROT -> J6`.
  Select a device/circuit for actual hub demand, inrush, voltage drop, short
  protection and thermal dissipation; the converter's 8 A target is a combined
  budget, not a per-port rating or an automatic J6 current-limit setting.
- PCB-B/STM will control the feed through a guarded operator UI request.
  Reserve control and useful power-good/fault feedback capacity across J10;
  names, polarities, number of pins and GPIO assignments remain TBD. Feedback
  must distinguish a command from observed power/device readiness.
- Keep J7 auxiliary protection independent of the hub switch. Audio is intended
  to use a compatible powered-hub port; J7 is a spare/DNP option, not a mandatory
  separate audio supply. Verify audio port and hub aggregate limits.
- E-stop alone must not remove hub, compute or logic power. USB power cycling
  is a maintenance action, not an emergency-stop function. Before cycling,
  stop active work, bring the arm/load to a safe supported state and disable
  motion permissions. Determine whether the maintenance operation also requires
  actuator isolation; UI Disable alone is not isolation. Unknown readiness blocks
  a software cycle. Do not rely on communications that the cycle itself removes.
- After restoration, require device re-enumeration and fresh readiness checks.
  No automatic mission restart or actuator re-enable; require fresh deliberate
  enable. Preserve independent hardwired E-stop and no automatic motion restart;
  actuator power itself is allowed to return after emergency release.
- Verify upstream USB VBUS, bus-powered fallback and other backfeed paths:
  switching external hub power alone may not fully power down the hub/devices.
  Do not modify USB cables or assume full isolation without a qualified design.
- Normally ON and return-ON-after-STM-reset are agreed; remaining electrical
  fault-retry, off-time and shutdown sequencing require qualification. Never
  let an unknown hub state permit motion.
- User decision: no physical USB service switch. Hub power control is through
  the guarded UI only; do not allocate a panel contact for this function.

### Switch and panel decision register

| Function | Settled intent | Still to decide |
| --- | --- | --- |
| Main ON/OFF | Retain maintained hardware command to PCB-A master relay; separate from E-stop | Rocker/toggle/key type, illumination, exact part and shutdown indication; not a certified service isolator |
| Emergency mushroom | Retain independent hardwired drive/arm power removal; compute/logic/USB remain on | Exact contact blocks, mounting and required safety validation; current two contacts are not a certified redundant safety system |
| Drive / Arm Enable | Separate UI motion-permission requests; no physical buttons | Fresh-request, readiness and acknowledgement protocol; no automatic resume |
| Drive / Arm Disable | UI stop/reject-new-motion, supply stays on; arm holds with torque | Stop profile/completion and communication-loss fallback; not power isolation |
| STM power | Normally on with main power through autonomous protection; independent power-off removed | Protection selection and reset/brownout/disconnect safety behavior |
| STM Reset | Recessed momentary service button, separate from fault clear | Qualified PCB-B reset input, ESD/filtering, backfeed and controller-loss response |
| Orin shutdown/power button | Separate graceful request to verified carrier interface | Exact carrier header/polarity and acknowledgement; direct panel-to-carrier versus optional J11 routing |
| USB hub power | Electronic protected switch on PCB-A, UI only; NO physical service switch | Boot/reset/fault defaults and feedback circuit |
| Fault reset | Guarded UI action, distinct from Enable and MCU Reset; must not resume motion | Owning-controller implementation and final safety qualification |
| Display/panel wiring | CONFIRMED: single display/UI connector to PCB-A; STM still owns data via PCB-A pass-through to PCB-B | Exact display/link, pin count, protection and power domains; safety harness J9 remains separate under the display-only interpretation |

The old physical NC Disable / NO Enable arrangement is superseded by UI motion
permission. This does not authorize removing hardware stopping/interlocks.
Normal Arm Disable retains torque; emergency power interruption can drop loads.
The UI is not a safety-rated substitute for hardwired E-stop. A missing/hung
UI must not defeat the hardware stop path; inhibit release cannot itself enable.

Physical target: main, E-stop, recessed STM Reset and Orin Power. No independent
STM power or USB service button. No separate manual power-rearm button is planned;
final risk assessment can still require design changes before release.

### Simplified controller power and remaining Orin/fault-reset design

- STM remains powered with the main-switched logic rail. Remove the STM power
  button/latch and STM_SHUTDOWN_REQ_N/STM_SHUTDOWN_ACK reservations. PCB-B and
  panel have separate autonomous protection; neither needs software switching
  or dedicated power-good logic. Protection can still remove power on a fault.
- Reset/brownout/disconnection and USB/ST-LINK/I2C/ADC backfeed still need review.
  NRST is not a robot-disable input; /amr_stm/enable is software base-control
  gating, not arm or physical power isolation. Retain STM_ALIVE as an unresolved
  health/interlock reservation, not an implemented safety mechanism.
- Orin: a separate momentary compute-power request button through the same J8.
  For normal shutdown, coordinate safe stop/disable, then request Linux shutdown
  via a supervised software service or qualified carrier-button interface.
  Retain supply until shutdown completion is verified. A heartbeat loss or
  elapsed delay alone is not shutdown proof. For Rev A, leave the converter
  energized after OS shutdown rather than adding unqualified automatic cutoff.
  Reserve J11 for the exact carrier's power-button/wake interface, implemented
  as a suitable isolated contact-equivalent if required. Avoid discrete automatic
  cutoff/handshake logic for Rev A. Routing, button semantics, carrier identity, acknowledgement
  and wake policy must be qualified before assigning pins. A raw RESET pin is
  not a graceful-shutdown input.
- Fault reset: propose a confirmed UI action, not another physical button and
  not MCU reset/power cycling. Show the fault and affected subsystem; after
  the cause is removed, E-stop released and actuators disabled, submit a guarded
  clear request to the owning STM/ROS/arm fault logic. Do not blindly clear all
  subsystems or bypass existing safety-supervisor recovery. Successful clear
  leaves both motion permissions disabled, requiring fresh UI Enable actions.
  Actuator power returns automatically after emergency release with valid
  supply and power inhibits LOW; drive/arm motion permissions remain OFF.
  If the owning controller is unavailable, show reset unavailable.
- Routine whole-robot shutdown order: safe stop/support arm and disable both
  motion permissions, shut down Orin and verify completion, then main OFF.
  STM remains powered for monitoring until main OFF. Main OFF is an immediate cutoff,
  not an automatic graceful sequence; present a truthful safe-to-switch-off
  indication only after the required checks are designed and satisfied.

References for qualification, not proof of our installed board identity:
[NVIDIA power-on/off guidance](https://docs.nvidia.com/jetson/orin-nano-devkit/user-guide/latest/howto.html)
requires shutdown completion before supply removal;
[ST UM1724](https://www.st.com/resource/en/user_manual/dm00105823.pdf)
documents Nucleo supply selection and USB/external-power constraints.

### Panel mechanics and connector boundary

User follow-up: plan PCB-C as the operator-panel/interconnect board, with final
size/build subject to selected parts and mechanical layout. See its dedicated plan.
Switch hardware means actual switch bodies, NC/NO contact blocks, LEDs and
mounting. Panel-mount the mushroom and industrial buttons so enclosure
mechanics carry operating forces. PCB-C can collect short local connections
and carry the operator-facing LEDs and display connector/mounting interface.
Prefer manufacturer PCB-terminal main and mushroom controls; enclosure support
and direct PCB connection are compatible. This is a planning allocation, not
approval to create or fabricate a third KiCad board yet. Safety contacts
must remain direct copper/contact paths, never display firmware or an I/O
expander. A combined plug would need deliberate separation/keying/rating review.

Interpret the requested single connector as display/UI -> J8 on PCB-A,
carrying display power/data and any accepted low-current UI buttons/indicators.
PCB-A passes display data to STM through J10; no separate UI cable to PCB-B.
J9 remains the distinct hardwired main/E-stop connector. If the
intent is ONE connector for the entire panel including safety contacts, revise
J8/J9 as a combined rated interface before pinout work; do not silently merge.

### PCB-C LED and component allocation

Operator-facing indicators were already planned in addition to PCB-A's local
service LEDs. Allocate the visible indicators to PCB-C/the enclosure panel:

| Indicator | Intended source/meaning | Status |
| --- | --- | --- |
| Main power | Conditioned presence of the switched system bus, not merely switch position | Planned hardware-derived panel indicator |
| Drive power present | Conditioned switched drive-rail presence, not permission to move or proof of relay integrity | Planned hardware-derived panel indicator |
| Arm power present | Conditioned switched arm-rail presence, not holding-torque confirmation | Planned hardware-derived panel indicator |
| E-stop active | Dedicated contact/status conditioning; not proof of open power contacts | Planned; sensing and open-wire detection still required |
| Fault / controller unavailable | Conditioned fault and health sources, with a defined indication for loss of STM/display communication | Planned; source priority and failure indication TBD |
| STM / Orin status | Separate supply-present and controller-alive/OS state if useful; never infer safe shutdown from one power LED | Optional; display can carry detailed state |

PCB-C scope: indicator LEDs or connectors for panel lamps/illuminated buttons,
defined LED current limiting, switch contact interconnects, display module
connector and mechanical support, local decoupling/ESD protection appropriate
to the selected interface. A display module may supply its own controller;
do not assume PCB-C needs an additional MCU. Keep relay coils, actuator power,
fuses and high-current power switches on PCB-A. No STM power latch is planned.
PCB-B retains STM and display-data ownership.

Retain PCB-A drive/arm and useful rail LEDs as small service indicators rather
than removing them because the panel duplicates their information. Panel LED
drivers on PCB-A must be designed for the additional load; do not simply wire
panel LEDs in parallel with existing on-board LEDs. Define current limiting
and return paths once, and include LED/display/driver demand in the logic
budget when parts are selected. Hardware-derived status indication must not
depend on display firmware; LED colors and exact styles remain unselected.

## Root review before connecting Sheet 07

Latest follow-up: the previously missing Sheet 06 pins and three root issues
below are now resolved in the saved design. Netlist confirms all four fused
converter inputs, common PACK_NEG, MOD1-to-arm power and U4-to-INA226 power.
Root SDA/SCL directions and uppercase ARM_7V5_UNSW_POS now match children.
The earlier bullets are retained as the review history, not outstanding faults.
Sheet 07 external connections and full-root ERC remain pending.

- Pack Entry SYS_BUS_POS reaches the branch fuses and U1 VBUS filter.
- Pack and arm Kelvin pairs reach their respective INA226 filters; arm output
  reaches U2 VBUS filter. The earlier-sheet PACK_NEG returns are joined.
- The Regulators Logic root symbol has NO sheet pins yet. Its PACK_NEG is
  therefore a separate net, and converter inputs/outputs are not integrated.
  Import its 12 child interfaces, then connect each by exact net name. Matching
  child labels on different sheets do not join them without parent wiring.
- Connect F4/ARM_CONV_FUSED_POS to MOD1 input, F6/ORIN_CONV_FUSED_POS to
  MOD2 input, F7/LOGIC_CONV_FUSED_POS to U3 input, and reserved F8/
  USB_AUX_FUSED_POS to MOD3 input. F8 is now populated in the intended assembly
  because it is the only USB input feed;5A hot/inrush qualification remains open.
- Connect Sheet 06 PACK_NEG to the common return; LOGIC_3V3 to Sheet 05;
  ARM_7V5_UNSW_POS to Sheet 04. Route LOGIC_5V, ORIN_PWR_POS, USB_5V,
  LOGIC_5V_SENSE_DIV and MON_3V3_SENSE_DIV to Sheet 07 as appropriate.
- Current Monitoring child labels are already I2C_SDA Bidirectional and
  I2C_SCL Input, but both ROOT pins still say Output. Synchronize root pins.
- Arm Safety root pin says ARM_7v5_UNSW_POS; child says ARM_7V5_UNSW_POS.
  Correct the lowercase v in the root; do not change the correct child name.
- Sheet 07 is empty. Root control/connector signals remain incomplete. No
  full-root ERC clearance or hardware readiness is implied by netlist export.

## Connector placement list

Use Connector_Generic symbols below for schematic planning. A two-pin symbol
does not specify current capacity. No footprint until the exact connector,
wire gauge, temperature rise, voltage drop and mechanical retention are chosen.

| Ref | Value | KiCad symbol | Destination and purpose |
| --- | --- | --- | --- |
| J2 | DRIVE_PWR_OUT | Connector_Generic:Conn_01x02 | Switched battery power to MDD20A on PCB-B |
| J3 | ARM_PWR_OUT | Connector_Generic:Conn_01x02 | Switched/fused 7.5 V to SO-101 servo-power input |
| J4 | ORIN_PWR_OUT | Connector_Generic:Conn_01x02 | MOD2 output to the Orin carrier approved power input |
| J5 | Retired | Absent from current schematic | Function merged into J10; do not implement a second parallel supply path |
| J6 | USB_HUB_PWR | Connector_Generic:Conn_01x02 | Protected, STM-controlled switchable supply to a compatible self-powered hub |
| J7 | AUX_5V_PWR | Connector_Generic:Conn_01x02 | Independently protected spare/DNP 5 V output; audio intended through compatible hub port |
| J8 | PANEL_UI | Connector_Generic:Conn_02x10_Odd_Even | 20-position reservation for panel power, display link, LED outputs and shutdown controls |
| J9 | PANEL_SAFETY_SWITCHES | Connector_Generic:Conn_02x04_Odd_Even | Main-switch and direct drive/arm mushroom loops; old Enable pins retire in P3 |
| J10 | PCB_B_POWER_CONTROL | Temporary Connector_Generic:Conn_02x20_Odd_Even; physical connector TBD | Draft P3: protected power, monitoring, power inhibits, display, USB, reset pair and deferred Orin/health interfaces |
| J11 | ORIN_POWER_BUTTON_TBD | Connector_Generic:Conn_01x02 | Optional reserved dry-contact power-button interface, ONLY after exact carrier-header verification |

J1 BATTERY_IN_XT60 already exists on Sheet 01: do not duplicate it. MOD1-MOD3
already represent board-mounted converter boundaries on Sheet 06. No additional
external converter, shunt, or relay-coil harness connectors are intended.
Encoders, individual motor leads/current sensors, IMU and proximity connectors
belong on PCB-B; cameras and USB data terminate at the hub/Orin, not PCB-A.
No PCB-A USB data routing or USB receptacle is implied by J6.

## Power-connector logical pins

| Connector | Pin 1 positive | Pin 2 return | Status |
| --- | --- | --- | --- |
| J2 | DRIVE_SW_POS | PACK_NEG | Existing Sheet 03 output |
| J3 | ARM_PWR_OUT_POS | PACK_NEG | Existing Sheet 04 output |
| J4 | ORIN_PWR_POS | PACK_NEG | Existing provisional MOD2 boundary; output protection/polarity pending part selection |
| J10 draft P3 pins 1/2 | PCB_B_5V_PROT | PACK_NEG | U5 normally-on autonomous protection is drawn; temporary numbers and ratings unqualified |
| J6 | HUB_5V_PROT | PACK_NEG | U9/Q6 protection/control and RSH4/U8 monitoring are drawn; exact hub rating TBD |
| J7 | AUX_5V_PROT | PACK_NEG | NEW protected branch from USB_5V; shared 8 A total design ceiling with J6 |

The three *_PROT labels are future OUTPUTS of protective devices, not aliases
for the unprotected rails. Do not connect them directly to source rails merely
to finish the schematic. Choose fuse/eFuse/load-switch architecture and account
for drop, inrush, backfeed and trip coordination. A panel or auxiliary short
must not routinely collapse the STM or camera supply. Labels alone provide no
protection. Exact limits remain TBD; input F8 does not independently protect
each thinner output harness. High-current outputs require rated locking power
connectors or terminals, not generic 2.54 mm signal headers by assumption.

## J9: hardwired main and emergency panel interface (P3 drawn, panel pending)

| Pin | Net | Contact connection in the operator panel |
| ---: | --- | --- |
| 1 | MAIN_CTRL_FUSED_POS | Maintained main-switch supply |
| 2 | MAIN_SW_CMD_POS | Maintained main-switch return; switch closes 1 to 2 |
| 3 | SAFETY_MON_FUSED_POS | Feed through drive mushroom NC contact |
| 4 | DRIVE_ESTOP_OK_POS | Return from that NC chain to Sheet 03 |
| 5 | Reserved; former drive start disconnected in schematic | No-connect; do not bridge to 4 or reuse as GPIO |
| 6 | SAFETY_MON_FUSED_POS | Separate feed through arm mushroom NC contact |
| 7 | ARM_ESTOP_OK_POS | Return from that NC chain to Sheet 04 |
| 8 | Reserved; former arm start disconnected in schematic | No-connect; do not bridge to 7 or reuse as GPIO |

The two e-stop contacts may belong to the same mechanically latching mushroom.
This is one contact per actuator circuit, NOT a claim of redundant monitored
dual-channel functional-safety certification. P3 removes physical Disable
contacts from the panel target; PCB-A start/self-hold paths are already removed.
Separate mushroom status uses the proposed J8.17/.18 auxiliary contact pair;
loop return voltage is not proof that power contacts opened.
Verify stop priority, controller loss, automatic power return and prevention of
stale UI Enable/replayed commands. The drawn circuit is not safety-qualified.
Use panel mechanics to
support operating forces. The harness carries protected battery-level coil/
control signals, never the main load current. J9 must be keyed, rated for the
actual voltage/current and mechanically incompatible with low-voltage headers.
Main-control feed remains available before the master relay closes. Neither
the STM nor the display is required to interrupt these e-stop circuits.

## J8 and J10: reserve positions now, freeze pinout with PCB-B/panel

The positions below are an older provisional capacity check, not a frozen pinout.
Retain the single UI-to-PCB-A route and reconcile added hub control/feedback
and proposed power-button handshake signals before assigning pins; do not
silently reuse an occupied reservation. J8/J10 may need more positions.
They are not permission to wire unimplemented
signals. NEW status/LED/control signals need circuit design, logic polarity and
power-off behavior review before harness release.

### J8, 20 positions

| Positions | Reserved use |
| --- | --- |
| 1-2 | PANEL_5V_PROT and display power return (new protected logic branch) |
| 3-5 | PANEL_DATA_A, PANEL_DATA_B, signal reference; physical layer TBD, not raw I2C |
| 6-10 | MAIN_LED_DRV, DRIVE_LED_DRV, ARM_LED_DRV, ESTOP_LED_DRV, FAULT_LED_DRV; new current-limited outputs |
| 11 | P4 PANEL_5V_PROT common-anode lamp supply; NOT a LED return wire |
| 12-13 | STM_RESET_CONTACT_A/B wired to J10.31/.32; local pass-through only; qualified reset circuit on PCB-B pending |
| 14 | Reserved |
| 15-16 | ORIN_BTN_PANEL_A/B, reserved floating contact pair to J11; keep isolated from other panel circuits until carrier verified |
| 17-18 | P3 proposed ESTOP_AUX_A/B low-current status-contact pair to PCB-A conditioning; not raw GPIO or relay-loop voltage |
| 19-20 | Reserved expansion |

Display 5 V/0.5 A is still an allowance, not a verified display rating. LEDs
for main, drive, arm and e-stop indication must have hardware-derived drive
paths; they must not rely on a running display/STM. Fault indication may include
conditioned controller requests but must distinguish a dead controller. Existing
on-board drive/arm LEDs stay intact; panel LED drivers are additional circuits.
Do not connect a remote LED directly across existing LED pins without checking
the shared current path. USB/audio power remains on J6/J7, not small J8 pins.

### J10: temporary 40-pin combined allocation, draft P3 (2026-10-08)

User requested temporary pin numbers. Use `Connector_Generic:Conn_02x20_Odd_Even`
as the schematic placeholder, reference J10, value `PCB_B_POWER_CONTROL`.
This is a planning pinout, not a released physical connector or harness. It
supersedes ALL earlier numbered J10 lists, including the 30-pin table below.
Reset-pair pass-through is implemented; other new reservations remain pending.
Final part/contact/wire/current ratings,
mechanical arrangement, noise performance and power-off behavior remain open.

H-In/H-Out/H-Bidir mean hierarchical direction relative to Sheet 07. L means
regular/local label: shared references, local interface circuitry or connector
pass-through. Use one hierarchical PACK_NEG port elsewhere on Sheet 07.
Planned/proposed rows are capacity reservations: use text notes and leave
unwired until supporting circuitry is designed. Existing rows may be wired
after replacing/checking the symbol. Never reuse old wires without rechecking
every printed pin number. Pin-1 protection remains on Sheet 06.

| Pin | Net / reservation | Intended label type | Status |
| ---: | --- | --- | --- |
| 1 | PCB_B_5V_PROT | H-In | Planned protected logic supply |
| 2 | PACK_NEG | L | Dedicated PCB-B load return |
| 3 | I2C_SDA | H-Bidir | Existing |
| 4 | I2C_SCL | H-Out | Existing |
| 5 | PACK_NEG | L | Signal reference |
| 6 | PACK_MON_ALERT_N | H-In | Existing |
| 7 | ARM_MON_ALERT_N | H-In | Existing |
| 8 | PACK_NEG | L | Signal reference |
| 9 | SYS_BUS_SENSE_DIV | H-In | Existing |
| 10 | PACK_NEG | L | Analog reference |
| 11 | DRIVE_BUS_SENSE_DIV | H-In | Existing |
| 12 | PACK_NEG | L | Analog reference |
| 13 | LOGIC_5V_SENSE_DIV | H-In | Existing |
| 14 | PACK_NEG | L | Analog reference |
| 15 | MON_3V3_SENSE_DIV | H-In | Existing |
| 16 | PACK_NEG | L | Analog reference |
| 17 | DRIVE_INHIBIT_HI | H-Out | Explicit power removal, NOT UI motion permission; LOW allows power when emergency return is present |
| 18 | ARM_INHIBIT_HI | H-Out | Explicit power removal, NOT UI motion permission; controller-loss behaviour unqualified |
| 19 | ESTOP_STATUS_N | L | P4 healthy-only receiver; PCB-B local 2.2k pull-down mandatory |
| 20 | Reserved (former DRIVE_ENABLED_STATUS) | None | Duplicate digital rail-status circuit deferred; detached text |
| 21 | Reserved (former ARM_ENABLED_STATUS) | None | Duplicate digital rail-status circuit deferred; detached text |
| 22 | Reserved (former MAIN_ON_STATUS) | None | Duplicate digital rail-status circuit deferred; detached text |
| 23 | PANEL_DATA_A | L | Planned J8 pass-through; physical layer TBD |
| 24 | PANEL_DATA_B | L | Planned J8 pass-through; physical layer TBD |
| 25 | PACK_NEG | L | Display-link reference |
| 26 | FAULT_LED_REQ | L | P4 request-only lamp driver input; watchdog deferred |
| 27 | USB_HUB_OFF_REQ | H-Out | Active-high service OFF request; normally ON and returns ON after STM reset, subject to protection |
| 28 | USB_HUB_FAULT_N | H-In | New provisional name; qualified fault feedback |
| 29 | Optional USB_HUB_PGOOD, deferred | None for now | Detached text; add only if justified by selected switch/diagnostics |
| 30 | PACK_NEG | L | Control reference |
| 31 | STM_RESET_CONTACT_A | L | Wired J8.12 pass-through; PCB-B reset conditioning pending, no direct NRST assignment |
| 32 | STM_RESET_CONTACT_B | L | Wired J8.13 pass-through; PCB-B reference TBD, not assumed PACK_NEG |
| 33 | STM_ALIVE | TBD | New provisional heartbeat/interlock reservation |
| 34 | ORIN_POWER_REQ | TBD | New provisional request to PCB-A carrier interface; NOT raw carrier pin |
| 35 | ORIN_SHUTDOWN_COMPLETE | TBD | New provisional qualified completion indication |
| 36 | ORIN_PGOOD | H-In | Optional converter feedback from Sheet 06 |
| 37 | ORIN_PWR_SENSE_DIV | H-In | Optional conditioned sense from Sheet 06 |
| 38 | PACK_NEG | L | Status/analog reference |
| 39 | B_LOCAL3V3_RX_BIAS | L | P4 PCB-B-local 3.3V optical receiver bias only, never PCB-A LOGIC_3V3 |
| 40 | Reserved | None | Leave unwired, no shared SPARE label |

All return pins share PACK_NEG electrically, but pin 2 is the dedicated intended
load-return allocation. Parallel ground paths do not guarantee zero load current
in reference wires; review impedance/routing and ADC noise. Choose a supply and
return contact each rated for the protected branch; do not assume this generic
symbol or a typical ribbon header is suitable. If selected contacts cannot meet
the load requirement, revise the pinout or connector rather than arbitrarily
parallel contacts. J2 drive power, J6 hub power and J7 auxiliary power stay separate.

USB feedback functions may be integrated or need extra circuitry; naming a pin
does not provide a fault detector. USB_HUB_OFF_REQ uses the agreed normally-ON,
return-ON-after-STM-reset policy; electrical qualification remains pending.
STM_ALIVE is a proposed health signal, not by itself a qualified
safety interlock. Independent STM shutdown is removed. ORIN_POWER_REQ is a
conditioned request, never a direct connection to unknown carrier pins/J11;
the carrier interface is still unqualified. Do not add automatic cutoff logic. Qualified
ORIN_SHUTDOWN_COMPLETE is distinct from heartbeat loss and converter PGOOD.
Hardware stopping and no-automatic-restart behavior remain mandatory.

### J10: previous 30-position signal allocation (historical only)

The table below is the superseded signal-only reservation, retained to avoid
losing signal requirements. It is NOT the approved combined power/control
pinout. Do not wire J10 against this table. Use draft P3 above for proposed
numbers; schematic implementation and final release are pending.

| Positions | Reserved use |
| --- | --- |
| 1-4 | PACK_NEG reference, I2C_SDA, I2C_SCL, PACK_NEG reference |
| 5-6 | PACK_MON_ALERT_N, ARM_MON_ALERT_N |
| 7-8 | SYS_BUS_SENSE_DIV, analog return |
| 9-10 | DRIVE_BUS_SENSE_DIV, analog return |
| 11-12 | LOGIC_5V_SENSE_DIV, analog return |
| 13-14 | MON_3V3_SENSE_DIV, analog return |
| 15-16 | DRIVE_INHIBIT_HI, ARM_INHIBIT_HI (PCB-B outputs) |
| 17-20 | New conditioned ESTOP_STATUS_N, DRIVE_ENABLED_STATUS, ARM_ENABLED_STATUS, MAIN_ON_STATUS |
| 21 | Signal return |
| 22-24 | PANEL_DATA_A/B pass-through and signal reference |
| 25 | STM_SHUTDOWN_REQ_N pass-through from J8 |
| 26 | Reserved compute/shutdown status, interface TBD |
| 27 | FAULT_LED_REQ, new conditioned panel-driver request |
| 28-29 | Optional protected ORIN_PGOOD and ORIN_PWR_SENSE_DIV, pending converter |
| 30 | Spare |

Return positions share the intended PACK_NEG electrical reference but require
layout/harness return-current control; they are not isolated grounds. J10 now
includes a dedicated load-return allocation formerly provided by J5. Do not
use the signal-reference contacts as the intended PCB-B load-return path.
No supply connection to Nucleo 3.3 V is provided here: do not parallel PCB-A
LOGIC_3V3 with the Nucleo regulator. Review unpowered STM backfeed through I2C,
alerts and analog inputs. No raw battery-level e-stop/enable nets cross J10.
Voltage-derived enabled status proves rail presence, not certified relay-contact
integrity. Dedicated e-stop status may need additional contact/conditioning.

## J11 and deferred interfaces

J11 is a reserved pair, not a generic 5 V GPIO output. Freeze pin 1/2 functions
against the actual Orin carrier power-button header, then design the normally
open momentary contact interface. Do not assume pin 2 is PACK_NEG or use an
arbitrary carrier header. A shutdown request does not prove OS shutdown or
safe main-power removal. Orin interface/operating procedure still needs design;
STM has no separate shutdown step. Connector placement does not implement it.

Do not add legacy voltage-display connectors by default; they remain optional
DNP fallback interfaces. Chassis bonding and a dedicated chassis terminal need
an explicit grounding/EMC decision; do not silently connect metal chassis to
PACK_NEG. Final connector families/keying and all physical pinouts are TBD.

## Placement sequence

The sequence below is the original connector-population checklist, not a current
completion report. For P3, preserve already-completed work and follow the migration
summary at the top: relay/root start-net migration is complete; qualify status,
reset, controller-loss interfaces and both ends of the panel/PCB-B harnesses.

Retain J2-J4 and J6-J9; retire J5 when manually updating the schematic. Rename
J10 to PCB_B_POWER_CONTROL and use the draft P3 40-pin symbol/allocation above.
Wire only existing signals; keep planned/proposed rows as unwired text reservations.
J11 can be a clearly marked unpopulated reservation, or deferred
until the carrier is identified. Add explanatory notes for proposed protected
nets and unimplemented conditioning. First wire J2/J3 existing actuator outputs;
then design protected logic/peripheral outputs before the signal connectors.
Import Sheet 07 interfaces and complete the root only as each block is defined.
