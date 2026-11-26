# PCB-A component and source-design closure

## 2026-11-02 J8/J10 right-angle replacement complete

J8=CONNFLY DS1013-20RSIB-B-0; J10=DS1013-40RSIB-B-0. Canonical
schematic/PCB fields, notes, horizontal footprints and provisional 3D models
are saved. All 60 complete pad records, component placements and native
unit maps are retained. Root ERC0/0 and zero added DRC records. Project
numbering, physical cable/key/current and fit qualification remain open.
[Verified migration](_connector_right_angle_20261102/status.md).

## 2026-11-02 MOD3 capacitor and 3D-model update complete

The main schematic and PCB now retain C59/C60 as two 22 uF Murata
GRM32ER71E226KE15L output capacitors; C61/C62 are removed. Existing 1210
footprints, all other capacitor functions, U9 protection and USB load allowances
remain unchanged. The pair follows TI's 5 V/500 kHz prototype reference;
44 uF nominal and about 35 uF typical effective capacitance do not replace
physical transient, hot-current or OVLO qualification.

All 197 populated component footprints now have resolving 3D models. Nine new
project-local drawing-derived provisional assets cover 18 previously bodyless
references, including terminals, branch-fuse holders and inserted fuses, IDC
headers, L5, MOD3 and U14. MOD1 shows its two terminal blocks, not an entire
REES52 module. TP1-TP20 and H1-H4 are intentionally bodyless. Exact supplier
STEP downloads were blocked/gated; these additions are explicitly provisional.

Approved native F8/Save a Copy recovery was verified on a working copy before
promotion. All 221 retained footprint placements, native metadata and 605 logical
pad nets match the saved baseline/source. Root ERC: zero errors and warnings.
After zone refill DRC has 456 unconnected entries, 148 existing geometry/library
warnings and four unchanged optional/DNP parity warnings. No new geometry
finding was introduced. Placement, routing and physical qualification remain.
See [completion evidence](_mod3_caps_3d_20261102/status.md).

## 2026-11-01 completed common-terminal and fuse-order transfer

J2=691218410002; J3/J4/J6=691137710002, all saved on schematic AND PCB.
MOD1 retains two691137710002 blocks. Native transfer and609logicalpin/source
parity passed with all223poses/identities/attributes preserved. Arm output
order is now converter->F5->K5->RSH2->output; four intended pin-net changes,
drive/control/emergency/Kelvin unchanged. Root ERC0/0; fresh schematic visual
and independent native reviews passed. Zone refill clears replacement-related
positive/return clearance findings. NewJ3body top is1mm outside board edge at
retained placement; user placement correction pending, along with existing
unrouted/layout findings. No fabrication or current/thermal qualification implied.
See [completed transfer](_connector_arm_standardization_20261101/status.md).
Earlier pending-transfer statements below are historical and superseded.

## 2026-11-01 economical fixed terminals

Canonical schematic fields now select J2 Wurth691218410002, J6
Wurth691137710002 and MOD1 TWO691137710002 blocks. New project footprints use
exact7.62/5.00mm pitch and1.6/1.3mm finished holes. PCB artwork transfer remains
pending a current native F8 exception; all old connector models must be removed
from replaced footprints. F1 and all other connectors remain unchanged.
MPN/manufacturer/datasheet/assembly fields and affected Sheet06 notes updated.
ERC0errors/0warnings;223parts/149nets and every pin/net unchanged. Four physical
blocks are required despite only three schematic references. MOD1 mounting
holes/module body are not defined by its terminal footprint. Current/thermal,
fault coordination, fit, strain relief and vibration qualification remain open.
See [selection and evidence](_terminal_simplification_20261101/status.md).

## 2026-10-31 latest schematic checkpoint

Both lower-cost converter circuits are now saved in the canonical project:
MOD3 TPS56837RPAR buck and MOD2 LM51551DSSR boost with U14 TPS26630RGER
output protection. The main project contains258 electrical components/177nets;
the converter sheets account for19USB and47Orin physical parts.

Fresh `canonical-final-erc.json` reports0errors/0warnings. Independent
29USB/55Orin translation checks pass; all258 pin-net memberships match the
fully reviewed candidate, preserving the26 additional capacitor/COMP checks.
All192 pre-existing non-converter references retain their external connectivity.
Changed-sheet native renders were reviewed separately for readability.
PCB transfer/preservation remains pending at this checkpoint; placement deferred.

R90 and R92 are retired;45 new references are intentional. Canonical library
assets are local AMR_CostMigration entries, not dependencies on the candidate
folder. The existing F1 loop, relays, power connectors, sensing interfaces,
U9/Q6 behavior and firmware are retained. Qualification limits below remain.

## 2026-10-30 cost migration: applied source changes and pending work

2026-10-31 continuation: **USB replacement is now saved in canonical Sheet09**.
MOD3 selects TPS56837RPAR with external L5, complete EN/MODE/SS/bootstrap/FB
and capacitor circuits. R92 retired; exact economical precision resistor MPNs
populated. Fresh `canonical-usb.net` independently passes29 translation checks
and preserves192 non-converter references' external net memberships. Root
`canonical-usb-erc.json` reports0errors/0warnings; the main design now has219
components/145nets at this checkpoint. Existing U9/Q6/hub behavior is unchanged.
Orin replacement, connector substitutions and PCB transfer remain in progress.

J8/J10 source substitutions subsequently saved: CONNFLY DS1013 straight
20/40-position keyed IDC headers with project-defined top-view contact grids.
Fresh comparison `idc-graph-review.json` preserves all net memberships and
component references/UUIDs. New matching DS1016 harnesses are required;
existing Molex cables are not declared interchangeable. Power connectors stay
unchanged where exact AMASS polarity/variant evidence remains unresolved.

Supplier fields on U1/U2/U7/U8 retain INA226AIDGSR; U3 retains
LM2596SX-5.0/NOPB. F2–F9 now select Littelfuse0287 ATOF elements with
Keystone3557-2 holders. Existing provisional ampere values are unchanged:
1/15/7.5/7.5/15/3/5/2A respectively. Each fuse requires **one separate holder**;
four solder legs represent two poles. Custom holder lands were checked against
the maker RevC drawing. The initially proposed Littelfuse178.6165 holder was
rejected for unresolved snap retention on our1.6mm board.

Independent before/after exported-net comparison (`before.net` versus
`after-fuse.net`) preserves all215 component references and146 net memberships.
This is a schematic-source check; PCB artwork transfer is still pending.
F1's external positive-only fuse loop and K1/K3/K5 remain unchanged.

USB/Orin controller circuits are being integrated; earlier TDK/TPSM module
selections below are superseded as design direction, not evidence of completed
native replacement. See [implementation plan](../docs/superpowers/plans/2026-10-30-pcb-a-cost-migration.md)
and [reviewed circuit recipe](_cost_migration_20261030/converter-design.md).
Placement, physical ratings, models for changed packages and fabrication remain
open. No purchase or energizing is authorized by this source update.

Updated2026-10-13. Current engineering decisions supersede older TBD/ABB/10k
checkpoints. Source design selections are not measured ratings, an order,
fabrication release or permission to operate the robot.

Latest source selection: converter C8 nowKEMET C0805C104K5RACTU100nF50V X7R
10%0805. Three hidden fields only; graph/board unchanged. The separate
[startup guard](_usb_startup_20261013/Startup_Detail/README.md) uses supervisor
TLV803EA24DCKR (SC70-3, NOT inventedA24DBZR) and Nexperia74AUP1G07GW,125
(TSSOP5) with150k/220k pull-up/pull-down. Six shown parts represent four
additions+two replacements in a future combined RevB, not integration into
main PCB-A. Source graph/pin/nominal pad-map/ERC and primary visual checks PASS;
all-ramp leakage/reference/fast-collapse and inherited protection gates HOLD.
Main R45/Q6/U9/current path and all existing board copper remain unchanged.
Current evidence: [startup work packet](../docs/agentic/work/pcb-a-usb-startup-20261013.md).

Current boundary cleanup: MOD2 is now four power nodes, not an exposed raw6-pin
module. Local enable/trim belongs to its daughtercard. Only two isolated NC
placeholders disappeared; all real net endpoints/pads/placement are unchanged.
Main source194components/135nets/190nominal interfaces; ERC0, DRC0geometry/text
findings,439unrouted and4intentional-DNP parity warnings. Later converter support
evidence is in `_converter_closure_20261012/`; physical ratings are not released.

Separate [Orin converter project](AMR_Orin_Converter/README.md) now implements
the local12V circuit and supplied-maker nominal raw footprint. Its10electrical
parts/14total footprints/40pads do NOT add to the main-board counts above.
ERC0/DRC0placement/parity,27unconnected; no routing or physical qualification.
The [USB converter project](AMR_USB_Converter/README.md) now has17electrical
parts/12nets and21footprints/70pads in an unrouted70x95mm four-layer placement.
ERC0/DRC0geometry/parity,50unconnected. The separately drawn
[primary OV candidate](_usb_design_20261012/OV_Candidate/README.md) has11new
physical parts and7excluded-context symbols, ERC0 and independent bounded
source/readability PASS. These do not add to main PCB-A counts and are NOT
integrated. Proposed Q6=BSS138BK,215 and330ohm/10k gate network include hot VGS0
leakage screening; guaranteed comparator HiZ leakage, hot nonzero-gate/reset/
brownout/sink, dynamics and loop loss remain HOLD. Preserve R45=33.2k until the
complete monitor budget and integration review pass; do not just raise OVLO.

## Implemented in the native project

2026-10-13 further source continuation: all17USB daughtercard electrical references
have selected MPNs; C8/C9/R4/R5 metadata-only update preserves all values/nets/
footprints/UUIDs and board. Lifecycle/stock/assembly qualification is not closed.
Separate [RevB protection detail](_usb_margin_20261013/OV_Revision_B/README.md)
has3IC+16R+4C with two excluded endpoint contexts. It proposes removing Q6 and
the raw5V EN pull-up in eventual revision; main Q6/R43/R44/R47/R48 and R45 are
unchanged. Conditional EN/reset margins improve, but CM/POR/Schmitt/logicICC/
backfeed/fault-energy guarantees remain HOLD. Do not treat either candidate as
implemented or install both; prior dated model is not the current proposal.

| Area | Selected implementation | Boundary still to qualify |
| --- | --- | --- |
| Relay drivers | Q1 NVRGS055N06CLT1G; Q2/Q4 PMV280ENEA,115100V G1/S2/D3; D1 SS16; D4/D7 SMAJ24CA | Coil energy, hot/cold pickup, negative-node overshoot, suppressed release and actual contact duty |
| Gate feeds/clamps | R1/R5/R12 CRCW12064K70FKEAHP4.7k1%0.75W1206; D3/D5/D8 BZT52H-C12,115 SOD123F | 0.325W reference negative-coil stress; assembled Rth<=110K/W and pulse/repetition qualification |
| Emergency operator | IDEC XW1E-BV412MR, panel-supported2NC+floating1NO; no PCB-A BOM part | Actual NC inductive duty and auxiliary minimum-load reliability; see note below |
| Emergency status | R63=470ohm1%; remote PCB-C EOL470ohm1%; U11 TLV803EA30DBZR; R68=100k; new U13 SN74LVC1G17DBVR +C36 | Static logic margin improved; full temperature/swept-rail proof remains open, particularly below1.65V |
| Health net split | U10/U11/R68 -> AUX_HEALTHY_NODE -> U13 -> AUX_BUF_OUT -> R60/Q12 and R71/Q13 | Two loads removed from the weak pull-up; no connector allocation changed |
| Orin measurement | RSH3 WSK2512R0100FEA10mohm1%1W, four terminals | 5A screen50mV/.25W; INA226 nominal fullscale8.192A; hot-board/peak/calibration qualification |
| Main measurement | RSH1 CSS4J-4026R-1L00F1mohm1%, local four-terminal draft | Maker8W at70C terminal;30A30mV/.9W; INA226 nominal fullscale81.92A. Replaces0.75m: update calibration; copper/process/thermal qualification open |
| Arm measurement | RSH2 WSK25125L000FEA5mohm1%1W; same part/package as RSH4 | 7.5A37.5mV/.28125W; fullscale16.384A. Replaces3.75m: update calibration before use |
| USB measurement | RSH4 WSK25125L000FEA5mohm1%1W, four terminals | 6A screen30mV/.18W; nominal fullscale16.384A; thermal/peak/calibration qualification |
| USB OVLO | R45=33.2k0.1%, R46=10k0.1%; 6A nominal limit retained | Nominal5.184V; static extreme5.087-5.325V is NOT a guaranteed5.25V clamp. i6A overall+/-4% does NOT establish required5V+/-1%; possible nuisance OFF and hub/backfeed/inrush qualification remain |
| Logic buck | L4 SRP1265A-330M33uH8Arms/11AIsat; C12 UPW1V681MHD680uF35V; C14 UPW1C221MPD220uF16V8mm/P3.5 | LM2596 ripple/stability, diode stress and hot assembled operation remain to check |
| Logic catch diode | D10 Vishay SB560-E3/54, 60V5A Schottky, DO201AD15.24mm; replaces30V1N5824 | Same cathode1/switch and anode2/return nets. Assembled hot-loop loss, overshoot and temperature still require qualification |
| Monitor regulator | C16/C17 increased to4.7uF25V X7R1206 | Effective capacitance>=1uF at operating bias across temperature/tolerance; verify supplier part/model |
| Branch fuses | Eaton ATM elements1/15/7.5/7.5/15/3/5/2A for F2/F3/F4/F5/F6/F7/F8/F9; Keystone3568 PCB holder | F8 now populated for intended USB feed. Fuse coordination, circuit ampacity and derating are not established by nominal values. Order fuse AND holder |
| Main fuse interface | F1 Phoenix1720796 header +1777833 mate for external0498030.M fuse in supported04980900ZXT holder | Pin1 RAW+ to holder; pin2 FUSED+ return; BOTH POSITIVE, neither PACK_NEG. No bridge/hot-plug. Coding, hot-current, holder/harness support and fault coordination remain HOLD |
| Connectors | J1 XT60, J2 Phoenix1720796 six-leg, J3 Micro-Fit, J4 held legacyXT30 remap, J6 Mini-Fit, J8/J10 C-Grid III20/40, J9 Mini-Fit8 | Maker nominal drawing assignments; J4 variant/polarity, all physical mates/cavity views and hot current remain qualification gates |
| Master relay | K1 ACB36101 now has local ROUND_DRAFT footprint | Maker bottom pin map mirrored;3.2mm engineering round holes and conservative body envelope NOT sample/process qualified |
| Converter interfaces | MOD1/2/3 each use two1720796 headers, four logical power nodes | Supported external assembly, coded short harnesses and separately counted mates required. Not raw TDK/REES52 footprints or completed daughtercards |
| Local packages | U9 TIYWP0012A registered draft; K3/K5 nominal ACP331 draft; L4 maker land pattern | Board/process/assembly/sample acceptance required; package assignment is not release |
| Other components | Ordinary resistors/capacitors, VBUS1W resistors, LEDs, test pads and selected IC/transistor packages assigned | Generic procurement specifications still require exact orderable passives and bias/thermal checks |

WSK2512 pin1/current-left,2/sense-left,3/sense-right,4/current-right matches
Device:R_Shunt and the installed T1.19mm library footprint. Earlier WSL
two-terminal suggestions are explicitly superseded; do not fit WSL on this
four-terminal interface. Orin/USB current does not pass through INA226 itself.

The new U13 is a source-level correction, not merely a drawing cleanup.
Independent comparison verifies only R60.1/R71.1 change their existing nets;
the new buffer and decoupling add the expected pins. Hardwired drive and arm
emergency loops and root/child hierarchical interfaces remain unchanged.

## Design defaults that avoid repeated identity questions

Use supported, replaceable converter daughtercards. Retain REES52 RS1884
XL4016E1 for the arm. MOD2 selects adjustable TDK I1C2W010A120V-001-R;
19V is a90W capacity-planning scenario, not an installed-carrier voltage.
MOD3 selects TDK I6A24014A033V-001-R5V adapter, with8A converter reserve
and existing6A hub switch setting. Generic MOD symbols are adapter boundaries,
not the maker's raw six/seven pins: trim/caps/fuse requirements and mechanical
landings remain real implementation work, not solved by adding an MPN field.
The local PCB-A footprint now implements two power headers per interface;
the external assembly and internal local support circuits are documented in
[converter handoff](_physical_closure_20261010/converters.md), not completed
native daughtercards. Never interchange uncoded input/output power plugs.

Keep the Orin disconnected until its permitted input/polarity is established.
Use replaceable carrier/hub power-cable adapters; no PCB-A USB data routing.
Reserve a7-port-class self-powered USB3 hub with upstream-VBUS blocking for
four present peripherals and future USB audio. Exact installed camera model
does not block the PCB-A power architecture. Proposed panel HMI is5V smart
serial with a differential-link adapter; fit the current panel allowance or
explicitly revise its budget before endpoint design. No new panel controller
or firmware implementation is claimed.

Battery photo confirms Pro-Range12.8V18Ah4Cell3C. It does not prove BMS54A
capacity. Five-wire auxiliary function remains unidentified and unconnected;
no raw-cell tap connection to STM or INA226. F1 remains30A provisional.

## Important remaining gates

- Auxiliary NO open-contact voltage is about1.5-1.7V because of its parallel
  EOL, below the IDEC3V/5mA reference even though closed current exceeds6mA.
  The470ohm change improves current/noise margin; it does not independently
  qualify minimum-load switching reliability. Retain this explicit hold.
- U11 maximum rising reference is about3.189V. AP2112 rail startup/load/temp
  margin, comparator leakage/saturation, buffer thresholds, optocoupler CTR
  and receiver thresholds require combined corner and swept-supply testing.
- HIGH commissioning hold: current STM main.c initializes Enable true, and
  control_state.c can clear and re-enable in one update. Firmware is unchanged
  by user direction. Revised hardware must not run motion until fresh UI
  permission after boot/reset/emergency/reconnect is implemented and tested.
- Still required before critical-path routing/freeze: F1 external-holder support,
  positive-loop coding/hot current and guarded unfused path, K1 finished-hole
  fit/body datum, J4 factory polarity/revision, current-drawing/sample and harness
  qualification, supported raw module daughtercards, USB tolerance coordination,
  board envelope/stackup and verified high-current/Kelvin geometry.
  DNP reservations are not reasons to populate arbitrary footprints.
- All physical ratings, BMS/harness limits, combined current, inrush,
  reverse polarity, regeneration, fuse clearing and thermal/airflow evidence
  remain separate from the source checks. No simulation or hardware run.

## Evidence and sources

- Current native staging:190 footprints/600 pads/135 nets, zero tracks/vias/zones.
  All required fitted interfaces have nominal packages; four blank references
  are intentional DNP. ERC0; DRC0 geometry/text violations,439unconnected and
  four intentional-DNP parity warnings. See [layout progress](PCB_A_LAYOUT_PROGRESS.md).
- [F1 holder and interface evidence](_physical_closure_20261010/f1-mounting.md):
  the proposal is now integrated explicitly, not a qualified soldered MIDI holder.
- Current physical source/BOM/netlist/ERC and renders: `_physical_closure_20261010/`.
  `assembly_inventory.csv` is an engineering inventory, NOT a purchase order;
  prior component electrical evidence remains in `_design_completion_20261010/`.
- [Hardware source audit](_design_completion_20261010/hardware_identity.md)
  and [circuit source packet](_design_completion_20261010/circuit_choices.md).
- [Vishay WSK](https://www.vishay.com/docs/30108/wsk2512.pdf),
  [SB560 diode](https://www.vishay.com/docs/88721/sb520.pdf),
  [Bourns inductor](https://www.bourns.com/docs/Product-Datasheets/SRP1265A.pdf),
  [Nichicon UPW](https://www.nichicon.co.jp/english/series_items/catalog_pdf/e-upw.pdf),
  [TI buffer](https://www.ti.com/lit/ds/symlink/sn74lvc1g17.pdf),
  [TI eFuse](https://www.ti.com/lit/ds/symlink/tps25948.pdf).
- [Keystone3568](https://www.keyelco.com/product.cfm/product_id/306)30A catalog
  reference; installed holes1.78mm versus maker1.60mm need physical acceptance.
  3568-20 is yellow color coding, NOT a current-rating upgrade.
- Indian sourcing examples:
  [WSK10mohm](https://in.element14.com/vishay/wsk2512r0100fea/current-sense-res-0r01-1-1-w-2512/dp/1107429),
  [L4](https://in.element14.com/bourns/srp1265a-330m/inductor-33uh-20-8a-shielded/dp/2434078),
  [holder](https://in.element14.com/keystone/3568/fuse-holder-0-8-x-2-8mm-pcb-mount/dp/2504685),
  [7.5A fuse](https://in.element14.com/eaton-bussmann-series/bk-atm-7-1-2/fuse-blade-7-5a-32v-fast-acting/dp/2162441).
  D10 sourcing: [element14 India SB560-E3/54](https://in.element14.com/vishay/sb560-e3-54/schottky-rectifier-5a-60v-do-201ad/dp/2547233).
  Availability and pricing require a fresh check at ordering, no purchase made.
