# PCB-A placement and routing constraints

## 2026-10-31 cost-migration delta — placement deferred

Current user instruction is to finish component/circuit/footprint migration and
leave placement for a later session. Do not infer that an old module's accepted
position is suitable for a newly expanded discrete switching circuit. New parts
may be staged together; keep the user's outline, mounting holes and unaffected
positions intact. The earlier module-based branch descriptions below are
historical where superseded by the
[reviewed circuit recipe](_cost_migration_20261030/converter-design.md).

- USB TPS56837: local input ceramics between VIN8 and PGND9, compact
  SW6→L5 and BOOT7 capacitor loop, quiet output feedback to FB2. AGND3 and
  PGND9 join the common return with a deliberate quiet connection. Keep U9,
  RSH4 and hub connector in the same protected path; converter8A reserve does
  not raise U9's nominal6A setting. Exact HotRod copper, mask and paste lands
  require retention during library-to-board transfer.
- Orin LM51551: F6→inductor→rectifier→raw19V bank→TPS26630→RSH3→J4.
  MOSFET drain/switch, source/sense-resistor and local power returns carry
  input pulse currents, not just the smaller output average. Route separate
  Kelvin CS sampling from the sense-resistor body. Feedback samples raw19V
  before the eFuse; COMP/FB/RT/SS need quiet returns away from the switch node.
  The rectifier's common cathode/tab is live raw19V, not grounded heatsink.
- The output eFuse does not control initial input/raw-capacitor precharge.
  Keep source/BMS/F6/contact-inrush and thermal qualifications open. Layout
  cannot substitute for an input precharge circuit if actual stress requires it.
- New netclass assignments are preliminary constraints: raw Orin output to
  PWR_ORIN_OUT_UNSIZED; high-current Orin SW/source nodes to the input-power
  class with compact switching geometry; filtered CS/FB/COMP to SENSE_ANALOG;
  small gate/bootstrap switching nodes to SWITCH_LOCAL_UNSIZED. USB SW uses
  SWITCH_LOCAL_UNSIZED but its real current/loop geometry must be sized before
  routing. No default0.20mm track width is a power-current qualification.

Installed fuse removal/clearance must include the blade fuse body above the
holder, not just solder pads. Newly changed package3D models need separate
coverage checks; the retired modules' models must not represent the new parts.

2026-10-17. Engineering draft. No fabrication, purchase, energizing or current-rating approval.

## Current boundary

The canonical design has 211 footprints and 144 named PCB nets. The schematic
has 215 components/146 nets; its four intentional unassigned reservations are
not missing production footprints. Metadata synchronization is complete.
Routing has not started. The existing 240 x 180 mm rectangle and four copper
layers are a packaging concept, not an accepted enclosure or fabrication stackup.

2026-10-20: Kartik selected PCB Power for fabrication and assembly, retained
four layers, and accepted a no-more-than-200 x 200 mm board-size constraint for
their published fine-pitch assembly category. The existing 240 x 180 mm outline
has NOT been resized. Repacking, assembly-rail allowance and vendor DFM acceptance
are required before final mechanical placement. Source checked 2026-10-20:
https://www.pcbpower.com/technology/technical-capabilities-pcba

2026-10-19: the seven-part logic-regulator pilot, eight-part 3V3/sensing block
and complete 23-part Orin/USB converter placement are saved to canonical PCB-A.
See the [converter checkpoint](../docs/agentic/work/pcb-a-converter-placement-20261019.md).
No converter parts remain outside the outline. The live placement screen has
no hard failures, but eight connector-edge deductions remain and neither the
whole floorplan nor electrical/thermal routing constraints are frozen. Native
DRC still reports 474 unrouted connections, 146 library warnings and four
reserved parity findings. Do not route the staging arrangement wholesale.

## Functional floorplan

Keep the battery/fuse/master-relay trunk and its returns distinct from quiet
monitoring. Group each actuator branch around its fuse, safety contacts, output
connector and shunt as applicable. Place the direct Orin and USB converter blocks
as complete local circuits, preserving thermal, connector, fuse-removal and
mounting access. Keep their switching loops away from Kelvin, voltage-sense and
panel/control wiring. The lower open region is the provisional logic-regulator
pilot area; this does not freeze the upstream F7 or downstream distribution.

The pilot does not move connectors or reserve an enclosure mounting pattern.
Those mechanical and harness decisions need explicit review before placement
freeze. Ground continuity and return-current paths must be designed; functional
zoning is not permission to split the common return arbitrarily.

## Branch register

| Path / block | Layout requirements | Rating and release boundary |
| --- | --- | --- |
| J1, external F1 loop, K1, RSH1, distribution | Short heavy-current path with an equally deliberate return; retain protection sequence and external-fuse interface. Kelvin taps originate at the correct shunt terminals, not a remote current-carrying trace. | Battery/BMS identity and fault capability, connector contacts, fuse coordination, relay duty, shunt and copper thermal capability remain open. A 30 A provisional fuse is not a 30 A PCB rating. |
| Drive and arm | Preserve K3/K5 hardwired emergency power cuts, coil suppression/inhibit behavior and all source nets. Keep arm converter/output fuse/shunt and drive output current paths separate from sense circuitry. | Motor and arm sustained, startup, stall/regenerative and interruption cases require qualification. Individual motor sensors remain on PCB-B with the MDD20A. |
| F7 -> U3 -> LOGIC_5V | U3/C12/C13/D10/L4/C14/C15 form one local power circuit. Minimize input/catch-diode power-loop area, control switch-node copper, provide thermal spreading, and take quiet feedback from the output-capacitor node. | 1.28 A allocation and 2 A continuous stage goal are provisional, not measured capability. C14 stability/ESR/ripple, diode mounting, inductor loss and U3 thermal checks remain open. F7 and downstream placement are not frozen. |
| LOGIC_5V -> U4/U5/U6 | Put U4 input/output capacitors and each protection IC's local passives beside their actual pins. Preserve autonomous normally-on PCB-B/panel protection and separate load returns in the harness. | U4 100 mA reservation, branch protection thresholds, total logic load/startup and contact voltage drop need corner checks. |
| F6 -> MOD2 -> RSH3 -> J4 | Direct TDK i1C module on PCB-A with its source-associated input/output capacitors and enable parts; do not reintroduce an adapter harness. Keep module thermal/access requirements and Kelvin routing explicit. | Orin 63 W allowance requires about 5.47 A at 11.52 V. The former 5 A screen is insufficient evidence; exact carrier voltage and hot branch/module/copper capability remain HOLD. |
| F8 -> MOD3 -> U9 -> RSH4 -> J6 | Direct TPSM63610 with compact VIN/PGND and VOUT/PGND loops, quiet feedback and deliberate U9 transient path. Preserve MOD3 custom copper lands, mask margins and paste windows. | 4.60 A allocated hub load, nominal 6 A U9 setting and 8 A converter reserve are different quantities. OV/startup/backfeed/drop/thermal coordination is unresolved. No 8 A protected-hub claim. |
| INA226, dividers, I2C and panel/control | Locate each input filter at its associated IC/sense node. Route paired Kelvin signals away from switching nodes and shared high-current return impedance. Verify signal-voltage/reset/disconnect defaults. | A UI disable inhibits motion; it does not replace hardwired emergency power removal. Emergency release may restore actuator power while software permissions stay disabled until a fresh UI enable. No firmware change is made by placement. |

The USB branch here is **power delivery**, not a USB data interface on PCB-A.
Do not invent USB differential pairs or impedance requirements for this board.
The existing [device budget](PCB_A_DEVICE_POWER_BUDGET.md), current source and
connector plans remain authoritative; this register changes no allowance or pin.

## Rules still to be derived

Subsequent 2026-10-20 implementation: provisional calculated widths are now
stored in project netclasses, with separate 3V3/panel/protected-USB classes.
See [current applied settings](PCB_A_NETCLASS_ASSIGNMENTS.md). The paragraphs
below describe the earlier grouping/calculation stages; their statements that
all widths remain0.2mm or that no settings changed are historical, not current.
Final stackup, actual-length sizing and power-via qualification remain open.

2026-10-20 preliminary calculation is now available in
[copper sizing screen](PCB_A_ROUTING_SIZE_SCREEN.md). It compares 35/70 um
finished outer copper and recommends requesting 70/35/35/70 um four-layer DFM.
It does not close final sizing, fault survival or via-array qualification and
does not change saved netclasses. Repack and measure lengths before applying.

The 2026-10-20 grouping step creates 16 purpose-specific classes plus Default,
with 117 exact assignments and 27 intentional NC nets left Default. See
[full assignments](PCB_A_NETCLASS_ASSIGNMENTS.md). They retain existing
0.2 mm track/clearance and 0.6/0.3 mm via/drill as staging placeholders, NOT
accepted power-routing sizes. Power/return/switch classes explicitly carry
UNSIZED in their names. No current rating, via-array or copper-zone dimensions
are approved by these assignments. Final persisted checks belong in the task
checkpoint; this document is not evidence of a completed apply by itself.

Before assigning a power netclass, record for each path:

1. Exact fabricator service, layer stack, finished copper thickness, minimum
   clearance/annular ring/drill and any finished-hole or assembly limitations.
2. Sustained, startup and fault/interruption current cases; route length;
   voltage-drop budget; allowed temperature rise; and the relevant fuse time.
3. Worst-case ambient/local air and airflow. Current screening assumptions are
   40 C external and 60 C local electronics air, not measured enclosure results
   or permission for battery operation/charging at those temperatures.
4. Calculation method, assumptions and resulting trace/plane neck-down/via
   design, including connector, shunt and pad bottlenecks. Parallel layers/vias
   must not be credited with arbitrary equal current sharing.
5. Review status and the final mapping of all relevant nets to their classes.

Missing inputs leave the sizing record INCOMPLETE. Conservative proposals can
be evaluated, but must not silently become fabrication-approved rules.

## Next implementation sequence

Finish the logic power core and its input/downstream placement, then qualify
the direct Orin and USB blocks on the board. Review battery/branch, connectors,
mechanical access and quiet monitoring placement before a full placement freeze.
Route compact converter loops first, then main/branch power and returns, quiet
feedback/Kelvin/sense, hardwired safety and remaining control/I2C. Add and refill
deliberate copper zones only after the routing approach is established.

For each bounded change: exact-board IPC identity; before/after inventory and
actual pad geometry; save before DRC/export; courtyard/outline, native DRC and
rendered inspection; saved/reopened persistence; and independent risk-based
review. A clean configured-rule DRC would still not prove thermal, protection,
fabrication or hardware safety qualification.
