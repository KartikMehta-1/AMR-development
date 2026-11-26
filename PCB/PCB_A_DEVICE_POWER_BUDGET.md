# PCB-A device power budget and supply assignments

## 2026-11-02 current implementation clarification

The saved main schematic/PCB now use the protected direct-battery Orin branch
completed on 31 October, rather than the historical 19 V boost recipe below.
USB MOD3 remains TPS56837RPAR with 8 A converter sizing reserve, unchanged
4.60 A allocated load and nominal 6 A U9 protected path. C59/C60 now form its
two-capacitor output bank: 2 x 22 uF, approximately 35 uF typical effective at
5 V, following the TI reference. C61/C62 have been removed from schematic and
PCB. This simplification changes no device allowance or protection setting.
USB load-step, hot-current, startup, voltage-margin and thermal validation remain
pending. See [current evidence](_mod3_caps_3d_20261102/status.md).
Earlier dated boost/carrier and transfer-pending entries below are historical.

## 2026-10-30 cost migration in progress

Latest saved-source status2026-10-31: both complete USB/Orin circuits are now
integrated in the canonical schematic. Fresh rootERC0/0 and independent
translation/full-graph comparison pass (`canonical-final.net`). PCB transfer,
placement and physical power qualification remain separate pending stages.

The authorized cost migration replaces the expensive USB and Orin converter
modules with complete controller-based circuits directly on PCB-A. The exact
circuit recipe and review limits are in
[_cost_migration_20261030/converter-design.md](_cost_migration_20261030/converter-design.md).
Native integration and PCB transfer are still in progress; the dated historical
headlines below do not establish their current completion.

2026-10-31 saved-source checkpoint: canonical Sheet09 now implements the
complete TPS56837 USB circuit, with29 independent translation checks and fresh
root ERC0errors/0warnings. The Orin recipe is still being built on the candidate
copy; this distinction does not change any device allowance below.

- USB: TPS56837RPAR,8A converter sizing target; existing U9 nominal6A protected
  path and4.60A allocated load remain unchanged. No audio/USB reserve removed.
- Orin: LM51551DSSR boost,19V provisional,75W core sizing; TPS26630RGER
  protected output with4.70k ILIM has approximately3.56–4.10A limits. Retain63W
  allocation. Approximately67W lower-corner delivery does **not** close the75W
  continuous target or90W transient reserve. Neither target is silently erased.
- Carrier identity remains open. User supplied NVIDIA900-13767-0000-000 /
  SBC1053-16GB module, WVSH0405 cooling fan and WVSH0357 AC8265 NIC. These
  identify the module/accessories, not the carrier input-voltage/current limits.
- Output eFuse does not limit charging of boost raw capacitors through the
  inductor/diode. Input precharge, main-contact/F6/BMS coordination, dynamic
  overshoot, unknown carrier capacitance, loop stability and hot thermal
  performance remain qualification holds. No power-up or fabrication release.

The earlier price allowances are research estimates; reprice the entire new
power stage, including support/protection parts, before quoting savings.

Updated: 2026-10-13. Status: preliminary design allocation, NOT measured demand or
fabrication approval. Applies to the single SO-101 + Orin NX configuration;
the older Nano/shared-5-V architecture is a separate fallback.

Packaging update2026-10-13: Orin and USB converters are now approved for direct
PCB-A mounting with their local support parts, not separate final daughtercards.
This removes converter harness/interface losses but does NOT justify lowering
the retained worst-case budget without new copper/assembly measurements.
All voltage, current, thermal, startup and protection coordination holds below
remain. No allowance, fuse, shunt or U9 setting is increased. MOD1 is unchanged.
See [integration status](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md).

The [simplification baseline](PCB_A_REV_A_SIMPLIFICATION_PLAN.md) removes
independent STM shutdown but retains autonomous output protection. No load
allowance is reduced merely because the unimplemented power latch was dropped.

Current-source clarification2026-10-12: F8 is intended populated, not DNP.
U9 remains nominal6A; MOD3's8A/40W target is converter reserve, not an8A
protected hub entitlement. The allocated4.60A load has1.40A nominal headroom
against that setting, before tolerance/thermal/inrush qualification. There is
no additional8A AUX branch in the present source; J7 is an intentional DNP.
The selected i6A overall+/-4% conflicts with the existing USB voltage/OVLO
screen. Converter support circuits and coordination are now active source work;
the old implementation order below describes earlier completed/pending history.

The reviewed [Orin12V daughtercard](AMR_Orin_Converter/README.md) is now a
source/placement draft.5A is a conservative planning screen, NOT a hardware
output limit.60W nominal does not close the63W assembly allowance; at11.52V
that allowance needs5.469A. Hot branch/shunt/harness/copper capability and exact
carrier voltage remain HOLD; no budget/fuse was raised to conceal the gap.
The [USB replacement daughtercard](AMR_USB_Converter/README.md) now has a native
schematic and initial unrouted placement, plus a separately drawn independent
primary-OV candidate. The current [RevB control detail](_usb_margin_20261013/OV_Revision_B/README.md)
supersedes the earlier wired-OR proposal. These are NOT integrated: native
R45/U9/J6 remain unchanged. RevB's stronger conditional EN/reset margins do not
close common-mode/Schmitt/logic-current accuracy, startup/brownout/backfeed,
dynamics or total loop drop. Independent RevB review is pending. Old Q6/HiZ
issues still belong to the unchanged main circuit.
Source progress does not prove6Acontinuous hub delivery or8Aload
capacity, and no device allowance/fuse was raised or current sensor bypassed.

## 1. Design rules and evidence

- An **allowance** below is an engineering placeholder for sizing, not a device
  datasheet maximum. Replace it with exact hardware data and measured sustained,
  startup, and transient demand. Do not infer a fuse rating from these totals.
- Orin NX module power modes extend to 40 W in supported configurations. Module
  power is not complete carrier input power; reserve carrier, storage, cooling,
  and radio consumption separately. [NVIDIA power guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html)
- LM2596 is a 3 A-class IC, not proof that our unvalidated PCB delivers 3 A.
  Target 2 A continuous for the logic stage, subject to thermal, inductor,
  diode, capacitor and layout verification. [TI LM2596](https://www.ti.com/lit/ds/symlink/lm2596.pdf)
- AP2112 is a 600 mA-class LDO; use a much smaller 100 mA design reservation
  here. At 5 V to 3.3 V this dissipates about 0.17 W, excluding quiescent loss.
  Check temperature rise with the actual PCB. [Diodes AP2112](https://www.diodes.com/datasheet/download/AP2112.pdf)
- Exact Orin carrier, hub, wrist camera, display, motor/encoder nameplates,
  relay coils, and battery/BMS ratings remain selection/measurement gates.

2026-10-09 battery continuation supersedes the earlier 100-ohm main-gate screen:
native R1 is now 4.7k; R2/D3 and all nets unchanged. User-approved common CP
relays for K3/K5 replace the earlier mixed CP/CPH budget. Conditional K1 CB
plus two CP coils screen4.0188W at14.7V nominal20C resistance; three ideal-clamp
gate feeds give4.0441W before LEDs/other circuitry. At -10% reference resistance
coils alone screen4.4653W; these are fixed20C arithmetic, not hot/cold extrema.
See [common relay update](PCB_A_COMMON_RELAY_UPDATE.md) for F9 and incremental
K5 demand. Hot pickup/drop and self-heating remain unverified.
Proposed warm enclosure screen: 40 C exterior / 60 C local
electronics air, not battery charging/operating permission. R1's normal DC
heating screen is improved; transient/leakage/timing and exact D3 part remain open.
The aggregate 5 W allowance below must not be accepted without completing the
budget at defined corners. See [relay-driver selection](PCB_A_RELAY_DRIVER_SELECTION.md).
No budget number was silently changed to a measured or approved limit.
See [battery power-path review](PCB_A_BATTERY_POWER_PATH_REVIEW.md) for photo,
charger uncertainty, revised gate calculations and reproducible audit evidence.

### Identity evidence located in the repository

- `docs/architecture/jetson_orin_nx_device_profile.md`: Orin NX 16GB-class,
  OS model string `NVIDIA Jetson Orin NX Engineering Reference Developer Kit`.
  This is evidence for the platform, not the carrier's electrical part number
  or the power adapter label. The enclosure CAD is named for an Orin Nano
  Super dev kit; mechanical model naming is not proof of an electrical rating.
- The same device profile records `Realtek 4-Port USB 3.0 Hub` and
  `Realtek 4-Port USB 2.0 Hub`. These enumeration names may describe the two
  halves of one hub or onboard hardware; they do not prove a separately
  powered external hub's model, input voltage or port current capacity.
  `docs/hardware/Component_specifications.md` section 13.1a still says TBD.
- Wrist-camera YAML selects `/dev/video0` and generic USB camera settings,
  with no manufacturer/model. CAD bought-outs include Logitech C310 assets;
  upstream SO-ARM100 documentation lists Vinmooog and 32x32 UVC alternatives.
  None of these alone establishes which camera is installed on the wrist.
- Therefore retain the provisional allocations below; do not substitute an
  upstream example or a CAD download for a confirmed installed-device rating.

## 2. Logic branch: PCB-A U3, LOGIC_5V

Connector consolidation: `PCB_B_5V_PROT` and its dedicated load return now
belong in J10 `PCB_B_POWER_CONTROL`, replacing separate J5. This changes the
harness, not the load allowance or the need for autonomous protection.
Contact numbers, ratings, voltage-drop and thermal checks remain pending.

Panel allocation now applies to planned PCB-C; see
[PCB_C_OPERATOR_PANEL_PLAN.md](PCB_C_OPERATOR_PANEL_PLAN.md). No second display
allowance is added. Itemize visible LEDs, link electronics and output protection
by actual supply rail once parts are chosen. The existing
0.50 A allowance is provisional, not proof that all PCB-C loads fit. The P4
common-anode lamp draft uses PANEL_5V_PROT: reserve up to 35 mA within the panel
allocation for five bare LEDs with individual provisional 470-ohm resistors.
This leaves 465 mA of the current allowance for display/link electronics, not a
verified display rating. Increase the allowance if selected loads need more.
Existing battery-fed service indicators stay in their own branch budget; do
not count the remote lamps there as well.

Path: SYS_BUS_POS -> existing logic input fuse F7 -> LOGIC_CONV_FUSED_POS
-> U3 LM2596 -> LOGIC_5V -> protected load branches. References are from the
current KiCad design, not the older conceptual fuse numbering.
PCB-B's rows total 0.67 A at 5 V, excluding motor load current. Keep PCB-B and
panel protection normally on with main power, with no software enable or
dedicated power-good circuit. A roughly 1 A PCB-B threshold is only a candidate;
startup, tolerance, voltage-drop and protection coordination remain unverified.

| Device / load | Quantity | Allocated current at 5 V | Power | Proposed supply route / limitation |
| --- | ---: | ---: | ---: | --- |
| Nucleo-F401RE including ST-LINK | 1 | 0.30 A | 1.50 W | Protected PCB-B feed to E5V; excludes external sensor loads below |
| HN3806 wheel encoders | 2 | 0.10 A total | 0.50 W | PCB-B protected 5 V encoder connectors; 50 mA each is an allowance, verify installed units |
| HC-SR04 proximity sensors | 4 | 0.08 A total | 0.40 W | PCB-B protected 5 V connectors; 20 mA each allowance; retain 3.3 V echo conditioning |
| ACS758 current-sensor electronics | 2 | 0.04 A total | 0.20 W | PCB-B filtered 5 V; this is IC supply current, NOT motor current |
| BNO080-family IMU breakout | 1 | 0.05 A input-equivalent reserve | 0.25 W | PCB-B local 3.3 V regulator/Nucleo rail after regulator-budget review; exact breakout identity TBD |
| PCB-B interface/ADC/level-shifter reserve | group | 0.10 A | 0.50 W | 5 V and PCB-B local 3.3 V as selected; no extra external loads hidden in Nucleo row |
| Graphical panel, link and five remote lamps | 1 | 0.50 A | 2.50 W | Separate current-limited PANEL_5V branch; includes 35 mA lamp reservation, selected loads must fit or budget must increase |
| PCB-A U4 3.3 V branch, including spare capacity | group | 0.10 A input | 0.50 W | AP2112 input, includes its downstream INA226/monitoring loads; do not count those twice |
| Divider networks / small indication reserve | group | 0.01 A | 0.05 W | Only low-current 5 V loads; battery-fed safety LEDs are budgeted separately |
| **Allocated total** | | **1.28 A** | **6.40 W** | All rows are provisional sizing allowances |
| **Converter design target** | | **2.00 A continuous** | **10 W** | 0.72 A remaining allocation margin, not permission to add arbitrary loads |

Power the Nucleo via the manufacturer's E5V power-selection arrangement,
not by tying external 5 V to USB VBUS. Verify board revision/jumpers and the
external-power/USB sequence before connection. ST-LINK USB remains the data
path. [ST UM1724](https://www.st.com/resource/en/user_manual/DM00105823-.pdf)

### PCB-A LOGIC_3V3 is a monitoring rail, not the Nucleo regulator output

| Downstream load | Allocation at 3.3 V |
| --- | ---: |
| Four INA226 ICs plus pull-ups/alerts/filter leakage reserve | 20 mA total |
| Draft emergency-window/supervisor/opto-driver reserve | 15 mA |
| Future PCB-A monitor/supervisor circuitry reserve | 15 mA |
| Unallocated headroom | 50 mA |
| **Reserved branch capacity** | **100 mA** |

The INA226 IC itself draws only 330 uA typical; the 20 mA row is deliberately
larger and includes surrounding circuitry, not a claim that each IC draws
5 mA. The four channels are system bus, arm, Orin and USB hub.
[TI INA226](https://www.ti.com/product/INA226)

The emergency-status draft consumes part of the existing monitoring/supervisor
reserve, not an additional 5V load counted twice. Its receiver is biased from
PCB-B local 3.3V through J10.39 and loads that separate domain; reserve 2 mA in
PCB-B interface capacity for the receiver and mandatory local 2.2k pull-down.
Exact LED-drive, leakage, rail tolerances and thermal currents remain to qualify.

Do not directly parallel U4's LOGIC_3V3 with the Nucleo's own 3.3 V output.
Use distinct PCB-B local-3.3-V and PCB-A monitor-3.3-V domains. Review I2C,
alert and analog-sense back-power paths during faults, startup and service; use
powered-off-safe interfaces where necessary. Monitoring PCB-A LOGIC_3V3 does
not automatically measure PCB-B's local STM 3.3 V rail.

## 3. USB/peripheral branch: new PCB-mounted converter boundary

Path: SYS_BUS_POS -> F8 -> USB_AUX_FUSED_POS -> MOD3 5 V buck boundary
-> USB_5V -> U9 protected electronic hub switch -> HUB_5V_PROT/J6
-> qualified self-powered USB 3 hub -> peripheral ports.
MOD3, USB_5V, U9 TPS259480LYWPR and its Q6/support controls are drawn in
Sheet 06. USB_HUB_OFF_REQ and USB_HUB_FAULT_N reach J10.27/.28.
R45, hub/converter selection and protection qualification remain incomplete.
PCB-B must implement its local fault pull-up and qualified OFF-request defaults.
See [PCB_A_CONNECTOR_PLAN.md](PCB_A_CONNECTOR_PLAN.md) for the guarded cycling
requirements. USB control is UI-only (no physical service switch); the agreed
default is normally ON and return ON after STM reset, subject to supply and
protection state. STM and panel each use normally-on autonomous
protection; no STM latch is planned. Account for protection overhead once
selected; the budget is not measured demand. Prefer integrated hub fault
feedback; separate USB power-good circuitry is optional/deferred, not mandatory.
F8 is intended populated for the sole MOD3 input feed; the branch remains
unqualified for operation. Do not parallel USB_5V
with LOGIC_5V or Orin USB VBUS.

| Device | Quantity | 5 V current allowance | Power | Supply assignment / open item |
| --- | ---: | ---: | ---: | --- |
| YDLidar G4 plus USB adapter | 1 | 0.75 A | 3.75 W | Powered hub; provisional allowance, exact startup current/revision to verify |
| RealSense D455 | 1 | 1.00 A | 5.00 W | Qualified SuperSpeed hub port; allowance is NOT a verified D455 maximum or generic USB-port entitlement |
| Wrist webcam | 1 | 0.50 A | 2.50 W | Hub; exact camera unknown |
| SO-101 USB/serial adapter logic | 1 | 0.10 A | 0.50 W | Hub, only if adapter supports separate USB logic and servo power; inspect power paths |
| Hub electronics | 1 | 0.25 A | 1.25 W | Own consumption excluding downstream devices; exact hub unknown |
| Future speaker/audio electronics reserve | group | 2.00 A | 10.00 W | Intended via a compatible powered-hub port; allowance is not per-port entitlement. Exact device/voltage TBD |
| **Allocated total** | | **4.60 A** | **23.00 W** | Includes audio reserve; startup/inrush not yet characterized |
| **Converter design target** | | **8.00 A continuous** | **40 W** | 3.40 A / 17 W unallocated headroom; qualify transient response and input range |

Expansion update requested on 2026-09-24: increase the USB/peripheral target
from 5 A to 8 A and the audio allowance from 0.5 A to 2 A. The base peripherals
and hub account for 2.6 A; audio adds a 2 A reservation; 3.4 A remains spare.
This does not select a speaker, amplifier, hub or converter. A bare speaker
requires an amplifier; its output-watt rating is not its DC input requirement.
If the chosen audio assembly requires another voltage or more power, give it a
separately protected suitable supply and revise the budget; do not feed it
unregulated battery power merely because it is called a 12 V device.

Keep the existing panel allowance of 5 V / 0.5 A on LOGIC_5V as provisional,
not a statement that all displays use 5 V. A larger 5 V display may move to a
separately protected output from this peripheral converter after model selection;
then remove its allocation from LOGIC_5V to avoid double-counting. A display
requiring another voltage needs a suitable supply. Do not parallel the rails.

Historical HUB_5V/AUX_5V8A proposal is not the current implementation: HUB_5V_PROT
uses nominal6A U9; AUX J7 stays DNP. A high-current audio load need not
draw power through an ordinary USB port even when its audio data uses USB.
Protection and routing must keep audio transients from resetting cameras.

LiDAR/depth-camera identities and USB architecture come from current project
inventory. The camera manufacturer's [D455 page](https://www.realsenseai.com/products/real-sense-depth-camera-d455f/)
confirms the camera family, but its exact operating-mode maximum was not
established in this review; 1 A is an allowance pending the full datasheet.

The chosen hub must support its input voltage, total and per-port budgets,
USB bandwidth, current limiting, and prevention of upstream VBUS backfeed.
A larger supply does not increase a hub's per-port or aggregate ratings.
Check the selected hub and the applicable USB power contract;
[USB-IF power budgeting guidance](https://www.usb.org/sites/default/files/USB_Upstream_Facing_Port_Powered_Hub_White_Paper_0.9.pdf)
distinguishes downstream port allocations from available source power. If the selected hub
requires a different input voltage, revise the converter interface rather
than inject 5 V into an incompatible connector. Keep servo 7.5 V off USB VBUS;
verify that USB cannot keep the servo-power rail energized after e-stop.

## 4. Compute branch: MOD2, ORIN_PWR_POS

Path: SYS_BUS_POS -> F6 -> ORIN_CONV_FUSED_POS -> MOD2 -> ORIN_PWR_POS
-> exact carrier's approved power connector.

| Load within the compute assembly | Power reservation | Evidence |
| --- | ---: | --- |
| Orin NX module | 40 W | Supported upper power-mode planning case, not measured workload |
| Carrier and its conversion losses | 10 W | Allowance; excludes separately listed devices |
| NVMe SSD | 8 W | Allowance; installed part/startup demand TBD |
| Cooling fan | 3 W | Allowance; verify fan label and startup |
| Wi-Fi/Bluetooth hardware | 2 W | Allowance |
| **Assembly allocation** | **63 W** | Excludes separately powered USB loads |
| **Converter target** | **at least 75 W continuous; 90 W transient design reserve** | Qualification targets, not proven startup requirements |

If 19 V is confirmed for the exact carrier, 75 W is 3.95 A and 90 W is
4.74 A. A properly qualified 19 V / 5 A-class converter is then a candidate,
not a purchase selection. Output voltage, connector/polarity, input range,
UVLO, overshoot, inrush and thermal derating remain TBD. An OS model string
does not prove carrier identity. Compute remains on through actuator e-stop;
controlled Orin shutdown is a separate function.

## 5. Actuators and safety/control loads

| Load | Supply | Budget treatment |
| --- | --- | --- |
| Left Z2D30-12GN drive motor | Switched battery branch through K3 and MDD20A output 1 | Electrical running, startup and obstruction current TBD-MEASURE |
| Right Z2D30-12GN drive motor | Same branch, MDD20A output 2 | Electrical running, startup and obstruction current TBD-MEASURE |
| MDD20A electronics and conversion loss | Driver's motor-supply input, per its approved wiring | Included in future measured drive-branch input; no invented extra 5 V supply |
| Six SO-101 servos, including gripper | MOD1 7.5 V -> arm safety relay -> shunt/output fuse -> servo adapter power input | Existing XL4016 provisional sustained ceiling remains below 5 A; use 37.5 W only as a sizing ceiling case, not verified demand |
| Master relay coil/control | Main-control fused feed before master contact | Coil pull-in/hold current and full-pack voltage tolerance TBD by actual part |
| Drive/arm relay coils; battery-fed hardware LEDs | F9 safety/control feed; main coil is separately on F2 | Historical5W aggregate ALL-control allowance remains unqualified; use the current common-relay screen above and PCB_A_COMMON_RELAY_UPDATE.md, then include actual LEDs/clamps and defined corners. No separate drive/arm hold relays in the approved architecture |

The repository's previous '30 W / 12 V = 2.5 A per motor' estimate must NOT
be used as a verified electrical rating: the 30 W marking may describe shaft
output. Efficiency, PWM conditions and stall/startup demand are unresolved.
Do not deliberately stall actuators to fill the budget. Any motion-related
measurement needs a separately approved supervised procedure.

Arm converter overload can cause dropout even when the branch fuse does not
open. The six-servo simultaneous-stall estimate is not a supported operating
point. Fuse/relay/wiring ratings and arm supply selection remain open gates.

## 6. Battery-side calculation (not a runtime or fuse guarantee)

Use I_battery = P_output / (efficiency * V_battery), not the sum of currents
from different voltage rails. Illustrative efficiencies: logic 85%, USB 90%,
Orin 90%, arm 85%; replace with actual converter curves/measurements.

At nominal 12.8 V, using the allocated loads (6.4 W logic, 23 W USB,
63 W compute), a 37.5 W arm ceiling case, and 5 W safety allowance:

- Battery power before drive loads: 6.4/0.85 + 23/0.90 + 63/0.90
  + 37.5/0.85 + 5 = approximately 152.2 W.
- Battery current: approximately 11.89 A **plus measured drive-branch current**.
- At an illustrative 11.0 V under load: approximately 13.84 A plus drive.
  11.0 V is a calculation example, NOT a chosen BMS cutoff or UVLO setting.
- At full proposed converter capacity (10 W logic, 40 W USB, 75 W compute,
  37.5 W arm, 5 W safety): approximately 188.7 W, or 14.74 A at 12.8 V,
  before drive loads. Startup peaks still need separate characterization.

The 40 W USB supply alone needs approximately 4.04 A battery-side at 11 V
and 90% efficiency. F8's existing 5 A input-fuse placeholder is NOT validated:
review low-battery current, converter inrush, ambient derating and time-current
curves, then coordinate fuse, wiring and connectors. Any future8A protected
output path needs separate protection/copper/connector/drop/thermal design;
the present U9 setting is nominal6A. An old PWR_5A
net-class starting width is not adequate evidence. No fuse value is changed here.

No final whole-robot maximum or operating runtime can be claimed yet. BMS,
pack voltage range, drive demand and simultaneous transients remain unknown.
The existing 30 A main fuse and branch fuses remain candidates, not validated
by this calculation. Retain protected unregulated battery distribution and
separate fused converters; do not raise fuse values to solve supply dropout.

### Physical converter candidates (2026-10-09)

[India parts selection](PCB_A_INDIA_PARTS_SELECTION.md#4-converter-shortlist)
screens MOD2 TDK I1C2W010A120V-001-R and MOD3 I6A24014A033V-001-R, with exact
pin functions and India-facing listings. Retain MOD1 XL4016 and U3 LM2596.
Carrier-approved Orin voltage, loaded minimum and60 C module derating remain
open;9 V headline versus10 V detailed-table minima matter for the i6A/i7C.
Maker fuse types, decoupling, trim/sense/enable wiring and mechanical support
must be implemented after selection. USB8 A converter reserve does not qualify
the present approximately6 A U9 path, hub or output connector. No supply budget,
fuse, current limit, converter or native net changed in this sourcing pass.

## 7. Schematic implementation order

### Warm-enclosure main-path screen (2026-10-09)

Current provisional F1 is 30 A MIDI, not historical F0. Manufacturer typical
allowed load is 24 A at 65 C; use that row conservatively for proposed 60 C local
air, not as a guaranteed current limit. At illustrative 11 V, adding 10 A
drive-branch input gives 23.84 A allocated or 27.15 A full-capacity demand.
Actual drive input/startup is unknown: spare converter capacity is not proof
that all loads can operate simultaneously. Do not automatically raise F1.
Converter losses alone screen at 17.3 W / 21.2 W in those two cases; add relays,
protection and all compute/hub heat in the same enclosure. Battery must have
separately qualified cooler placement and charge/discharge limits.

1. Finish the two already-placed Sheet 06 sense blocks:
   - LOGIC_5V -> R28 (47k) -> LOGIC_5V_SENSE_DIV; R29 (10k) and C18
     (100nF) from sense node to PACK_NEG; TP12 on sense node.
   - LOGIC_3V3 -> R30 (47k) -> MON_3V3_SENSE_DIV; R31 (10k) and C19
     (100nF) from sense node to PACK_NEG; TP13 on sense node.
   - Sense nets are hierarchical outputs. Nominal values are about 0.877 V
     and 0.579 V. Final ADC acquisition/reference, fault-voltage protection
     and independent-power/backfeed handling belong in PCB-B review.
2. Defer the extra pre-relay 7.5 V divider for Rev A. Keep TP7 for manual
   regulator checks; U2 INA226 already reports post-relay arm voltage/current.
   This loses automated pre-relay diagnosis while the arm is disabled.
3. Add a PCB-mounted MOD3 carrier/daughtercard boundary for the USB buck, its
   input/output protection, output test point and optional voltage-sense pad.
   Do not assign physical module pins or footprints until a part is selected.
4. Add protected output connectors in Sheet 07: PCB-B logic, panel, USB hub,
   Orin and existing actuator connections. Keep regulators on PCB-A; external
   harnesses only run to loads. A panel short must be limited locally so it
   does not routinely collapse the shared STM supply; validate coordination.
5. Import new sheet pins, complete root wiring, then full-root ERC and review.
   Complete power sequencing, USB/signal backfeed, decoupling, EMI and thermal
   reviews before footprints/layout or energization.

## 8. Historical saved-file review on 2026-09-24

The following is an earlier checkpoint, not current wiring status. The 2026-09-25
saved-file review confirmed both voltage dividers wired and test points renamed.
Use the latest build-log checkpoint and simplification plan for next actions.

KiCad XML netlist export succeeded. U3 switch/output/feedback and U4 rails,
MOD1/MOD2 power boundaries and TP7-TP11 are present on the expected nets.
R28-R31, C18-C19 and TP12-TP13 are in the component list but do not yet occur
on connected nets. User has placed them; divider wiring is the next task.
TP7-TP11 still have generic TestPoint values. MOD2 selection remains TBD.
No schematic was externally edited; the KiCad editor lock is present. Netlist
inspection is not full ERC clearance, thermal validation or hardware readiness.

Software-only checks passed: `python agent_harness/software/validate_harness.py`,
`python agent_harness/software/run_static_contract_checks.py`, YAML parse and
power-allocation assertions, budget arithmetic, and `git diff --check` for
tracked changes. No firmware build/flash, runtime launch or hardware test ran.
