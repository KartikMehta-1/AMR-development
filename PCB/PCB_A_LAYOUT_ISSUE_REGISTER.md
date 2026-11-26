# PCB-A layout-readiness issue register

Updated: 2026-10-13. Status: schematic source closure and initial native PCB
staging progressed; unrouted, layout/rating qualification open.
Preserve the approved PCB-A/B/C architecture.

Current native export:194 components /135 named nets /zero ERC findings;
190 assigned footprints. [Component closure](PCB_A_COMPONENT_CLOSURE.md) is
the latest source checkpoint; two intentional health-buffer input net moves,
new U13/C36, hierarchy and independent emergency loops otherwise preserved.
D10 now selects SB560-E3/54 60V Schottky in the same DO201AD footprint;
overshoot, loss and assembled temperature remain unqualified. Older30V entries
below describe the preceding annotation-only correction, not the current part.

Current deltas supersede the older dated paragraphs/table descriptions below:
A01 all relay draft footprints assigned; K1 sample/process/body registration open;
A02 F1 positive-only external-holder interface assigned; actual holder/harness,
coding, guarded raw path and hot-current qualification remain open;
A03 driver/suppression/high-power gate-feed parts selected, hardware duty open;
A04 PCB-A two-header interfaces assigned; Orin local12V circuit and supplied-maker
nominal raw land now have a separate unrouted native draft, physical qualification open;
A05 R45=33.2k0.1% unchanged. All17 USB converter MPNs selected; isolated RevB
REF5025E/TLV1812/Schmitt-AND proposal supersedes the earlier wired-OR proposal,
with fresh ERC0/exact graph and primary visual PASS, NOT integrated.
Independent RevB review pending after reviewer credit failure. Conditional
reset/EN margins improve, but common-mode/Schmitt/logic-current accuracy,
startup/brownout/backfeed, hub/dynamics/inrush and loop-loss qualification remain
open. Old Q6/HiZ concerns still apply to the unchanged main circuit;
A06 exact U9 draft footprint assigned, assembler/process review open;
A07 all four shunts selected; main CSS4J draft and arm WSK footprints assigned,
calibration and high-current copper/thermal qualification remain open;
A08 J2/J8/J10 nominal lands assigned; J4 remapped legacy XT30 held draft assigned;
A09 U11A30/U13/470ohm EOL implemented, full swept-supply/contact reliability open.
A12 initial240x180mm/four-layer staging is saved, not optimized/frozen;190
footprints/600pads imported. DRC0 geometry/text findings,439 unrouted and4 explained
parity warnings. See [layout progress](PCB_A_LAYOUT_PROGRESS.md).
Electrical owns remaining source closure using replaceable adapters and sourced
defaults; do not repeatedly request missing consumer model names as design blockers.
Existing Enable=true firmware is a HIGH commissioning hold and remains deferred.

2026-10-12: MOD2 PCB-A boundary now has only four real power pins. Raw i1C
enable/trim stays daughtercard-local. Two isolated old NC pins/markers/unused
board declarations removed; real-net endpoints, physical pads and placement
preserved. Remaining four parity warnings are intentional DNP omissions.
Supported converter circuits and USB coordination are active follow-on work;
see [continuation](../docs/agentic/work/pcb-a-converter-closure-20261012.md).

2026-10-09 battery continuation: installed front-label evidence recorded;
R1 changed100 ohm->4.7k, its Sheet01 explanation updated, all nets preserved.
This closes the bounded normal-static gate-feed correction, NOT A02/A03 ratings.
See [battery power-path review](PCB_A_BATTERY_POWER_PATH_REVIEW.md).

2026-10-09 India selection continuation: [parts register](PCB_A_INDIA_PARTS_SELECTION.md)
progresses A01/A04/A08 without closing their hardware gates. K1 exact map is
confirmed; subsequent [physical maps](PCB_A_PHYSICAL_PIN_MAPS.md) close CP/CPH
Form-A nominal terminal geometry. Complete connector harness
orderability/tooling, and converter hot/low-input operation remain held.
J2 candidate needs6 physical solder pins for2 potentials; J8/J10 remain20/40
logical positions pending manufacturer numbering. No native part substituted.
Five-wire auxiliary battery monitoring reserved after pin/function verification;
no raw-cell connection, new AFE or released interface is added.

2026-10-10: user approved separate CP1a-12V / ACP331 relays for K3/K5 and
different J2/J3 power connector families. [Common relay update](PCB_A_COMMON_RELAY_UPDATE.md)
supersedes K5 CPH selection/budget. Native K1/K3/K5 now each have one four-pin
A/B-unit relay; separate L1-L3 representations retired, all nets preserved.
Footprints remain blank. [Switching/suppression review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md)
records the SMAJ18CA recommendation gap and unclosed physical qualification.

The earlier inventory in `_layout_ready_20261008/` predates the relay merge.
Current pin/net membership and source identity are in
`_relay_integration_20261010/after.xml` and `verification.json`. The previous
board-included count does not change: three excluded coil representations were
merged into three existing board-included relay references. This is not a
purchasing BOM; relay footprints are unassigned.

## Ordered closure work

P1 blocks physical-part/critical-interface freeze. P2 must close before routing
or release as specified. CLOSED applies only to the stated source task.

| ID / priority | References / area | Status and next action | Owner / evidence gate |
| --- | --- | --- | --- |
| A01 / P1 | K1A/B, K3A/B, K5A/B | CLOSED logical maps; all three draft packages assigned. OPEN physical qualification: CB K1 round3.2mm engineering substitute, finished-hole/sample/joint fit and unknown body datum; CP K3/K5 solder-process acceptance. Actual contact/coil duty remains held. | Electrical; exact maker maps and physical packets. Selection/placement is not rating or fabrication approval. |
| A02 / P1 | J1, F1/F2, RSH1, main path | CLOSED nominal F1 external-loop interface:1720796 header/1777833 mate, RAW+ out/FUSED+ back, supported04980900ZXT holder/0498030.M fuse separate. OPEN:30A provisional; coding, raw-path shielding, holder/harness/lug support and hot-current/fault coordination.12.8V/18Ah/3C does not prove BMS54A. RSH1=1mOhm CSS4J,24A24mV/.576W; excludes F2. Reverse polarity, inrush, copper and DNP precharge remain open. | Electrical; BMS/fault/combined-load evidence and fuse/harness/contact/shunt thermal qualification. Both F1 poles positive; no bypass/hot-plug. Maker8W at70C terminal is not ambient proof. |
| A03 / P1 | F2/F9, relay controls | Selected PMV280100V, SMAJ24CA,4.7k0.75W feeds and12V clamps implemented. Reference coil budget remains CB+CP+CP. OPEN measured energy/release, negative feed-node pulse, overshoot, cold/hot pickup and emergency contact interruption. | Electrical; suppression report, pulse/thermal/current screens, then separately authorized actual switching evidence. |
| A04 / P1 | MOD1/MOD2/MOD3, J3/J4/J6 | PCB-A two-header interfaces assigned. Orin native10part/14fp/40pad draft ERC0/DRC0placement/parity,27unconnected. USB native17part/21fp/70pad draft ERC0/DRC0placement/parity,50unconnected; nominal maker land and bounded source/preview checked. Retained XL4016 adapter open. Neither board routed/current-qualified; all fit/process/coding/hot ampacity remain HOLD. Orin5A is planning and60W does not close63W allocation. | Electrical; independent draft projects, not changes to PCB-A interfaces. Close protection budget before USB integration; routing/physical gates remain, no19V or energizing authority. |
| A05 / P1 | U9, R42-R48, Q6, RSH4/F8 | F8 intended population CLOSED. Current isolated RevB control detail has23physical+2excluded-context components/21nets/ERC0, exact graph and primary visual PASS. Supersedes old11-part wired-OR proposal, NOT integrated: R45=33.2k, oldQ6/gate network, U9/R42 and J6 unchanged. Conditional reset margin16.492mV; EN HIGH>=2.39045V/LOW<=0.09972V. Common-mode accuracy, exact2.5V Schmitt/logic current, partial brownout/backfeed/dynamics and complete hot/current path remain HOLD. Independent RevB review pending (credit failure).8A reserve is not an8A hub path. | Electrical; follow current [RevB review](../PCB/_usb_margin_20261013/primary-review.md) and [work packet](../docs/agentic/work/pcb-a-usb-margins-20261013.md). Close budget/POR/interface holds before main integration, then routing/physical review. Do not simply raise OVLO. |
| A06 / P1 | U9 TPS259480LYWPR package | Exact local YWP0012A draft assigned and nominal pin map checked. OPEN assembler capability/process for PowerWCSP, solder mask/paste escape and inspection. | Electrical + PCB Power; no generic12-lead substitution or fabrication approval implied. |
| A07 / P1 | RSH1-RSH4, INA226 channels | All four selected: main CSS4J1m; arm WSK5m; Orin WSK10m; USB WSK5m. Nominal Kelvin geometry independently reviewed. OPEN pulse/hot loss, actual copper and calibration; main/arm replace0.75m/3.75m. | Electrical + embedded; calibration before use. Main channel excludes F2; individual motor sensors remain PCB-B. |
| A08 / P1 | J2/J4/J8/J9/J10/J11 and PCB-C controls | J2 six-leg and J8/J10 drawing-derived footprints assigned; J4 legacy XT30 remapped placement candidate has factory polarity/revision HOLD. IDEC2NC+NO selected. OPEN revision/sample/harness, fasteners, hot current and switch contact duty. J11 remains DNP. | Electrical + mechanical + embedded; separate header/mating/wire-entry views and continuity. J9 cannot mate logic harnesses; auxiliary pair stays floating; no physical drive/arm UI-enable switches. |
| A09 / P1 | U10/U11/U13/Q12/U12, J10.19/.39 | Source buffer and U11A30/470ohm feed implemented. OPEN healthy-status fail-low at brownout/temp/faults and NO minimum-load reliability. PCB-B local2.2k pull-down/local3.3V bias; PCB-C floating470ohm EOL. | Electrical + embedded; combined corner/swept-supply and separate supervised checks. Status is not proof of contact opening or certified redundancy. |
| A10 / P2 | U3/U4/U5/U6, L4/D10/C12/C14 | OPEN before routing: actual capacitor ESR/ripple/bias, inductor saturation/DCR, diode/transient/thermal and protected-output startup/drop. U5/U6 are latch-off with EN tied high: STM reset cannot recover their supply faults. | Electrical; exact selected parts and safe whole-supply-cycle service procedure. Do not add reset logic silently. |
| A11 / P1 | PCB-B powered-off/reset interfaces | OPEN before pinout freeze: Nucleo supply/jumpers and USB/ST-LINK sequencing, driven ADC/I2C/alert backfeed paths, reset conditioning and PWM boot defaults. | Embedded; endpoint circuit and injection-current budget. PCB-A LOGIC_3V3 is not Nucleo local 3.3 V. |
| A12 / P2 | PCB-A envelope / cooling / current paths | Initial240x180mm/four-layer staging saved; not final placement. OPEN before freeze:40C exterior/60C local allowance, actual space/mounts/airflow, copper/stackup and high-current paths. Existing converter-loss screen17-21W is provisional. Battery needs cooler qualified zone; evaluate stud/busbar paths. | Mechanical + electrical + fabricator; dimensioned assembly, loss-of-airflow assessment and thermal/current evidence. Local PCB air is not battery charge/discharge permission. |
| A13 / P2 | Firmware / Orin / UI | DEFERRED as requested; required before revised-hardware motion: startup/reset/e-stop disabled motion state, fresh UI enable, STM drive / Orin arm ownership, stale-link recovery and no automatic resume. USB normally ON and return ON after STM reset. | Firmware + ROS/operator owners; separately requested implementation and tests. Schematic/ERC does not implement these contracts. |
| A14 / source | Root hierarchy / D10 / documentation | Root A2 hierarchy/stubs preserved; current194components135nets/ERC0. D10 selects SB56060V, not earlier30V annotation. F8 intended population corrected; MOD2four-node boundary and converter/F1 notes updated.190nominal packages assigned; only four DNP blanks. | Primary; fresh physical XML/ERC/PDF and source hashes. Source/visual gates distinct from ratings. |

## Fuse identity rule

Use current native references, not historical labels: F1 main, F2 master
control, F3 drive, F4 arm converter input, F5 arm output, F6 Orin input,
F7 logic input, F8 USB input (intended populated), F9 safety/control feed. Exact old-to-new
mapping, provisional currents and manufacturer candidates are in
[part-selection review](PCB_A_PART_SELECTION_REVIEW.md). That dated review's
D10 finding is now corrected; its other qualification findings remain open.

## Next working session

The [relay and driver selection report](PCB_A_RELAY_DRIVER_SELECTION.md)
records historical candidate research; the current switching/suppression review
and integration evidence close only logical relay realization. Native relay
symbols changed with verified backup, normalized-net/ERC and changed-page
visual checks. Footprints and A01/A03/A08 physical qualification remain held.

Close A01/A03 and A04 first: relay realization and actual module identities
determine significant footprint, power and mechanical decisions. Then complete
A05/A07/A08/A11 alongside selected-part footprints. Do not transfer all generic
symbols into PCB and treat their pads as verified. Update this register when
evidence closes a gate; never convert an allowance into a measured rating.

Later checkpoint supersedes the preceding no-layout statement: the native board
now contains the provisional outline and initial staging. No routing, purchase,
energizing or manufacturing release has been performed or approved. Qualify F1,
converter/USB coordination and physical interfaces before placement freeze;
then optimize short power/Kelvin/regulator loops and perform current/thermal
and process review before routing the final design.
