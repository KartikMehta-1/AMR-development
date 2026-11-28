# PCB-A actual-part and footprint decision review

## Current checkpoint: 2026-10-12

The dated review below is historical. Direct native component closure now has
194 components, 135 named nets, 190 assigned footprints and zero ERC findings.
The two-net reduction is removal of isolated MOD2 NC5/6 placeholders; its PCB-A
interface now has four power pins and raw enable/trim remains daughtercard-local.
All real connected net memberships, board pads and placement are unchanged.
R45 and four-terminal RSH3/RSH4 are selected; K1/K3/K5 are pin-complete relay
symbols, with held draft footprints on all three. Selected suppression, gate feeds,
monitor-buffer correction and connector packages are recorded in
[current component closure](PCB_A_COMPONENT_CLOSURE.md). This does not close
raw converter-daughtercard layouts, physical load qualification or fabrication.
D10 now selects SB560-E3/54 60 V; the earlier 30 V annotation-only correction
is superseded. Its assembled transient and thermal qualification is still open.
F8 is now populated in the intended assembly: it is the sole USB-converter feed.
The 5 A nominal element, hot/inrush coordination and complete USB branch remain
unqualified. J4 is a legacy XT30 remapped placement draft, not polarity proof.
F1 now has a nominal Phoenix1720796 external-positive-fuse-loop interface,
not a soldered MIDI holder. Separate0498030.M fuse, supported04980900ZXT holder,
1777833 mate, lugs/harness and hardware are assembly items. RAW+ and FUSED+ are
both positive; coding/hot-current/guarded raw-path and physical qualification
remain HOLD. Earlier mounting-unresolved statements below predate this source
interface realization; they do not release its actual installation.

2026-10-12 converter update: [Orin standalone draft](AMR_Orin_Converter/README.md)
now implements the local12V circuit and nominal maker TOP-view raw land. All
ten electrical parts have footprints; unrouted placement has14footprints/40pads
including four mechanical-only mounts. Fit/process, carrier and hot ratings remain
HOLD. [USB replacement recommendation](_converter_closure_20261012/usb_coordination.md)
is a proposal only; native R45/U9/J6 unchanged. Its2.21M calculation is reproducible,
but Q6 hot leakage, dynamic peaks and loop resistance still block integration.

2026-10-09 battery continuation: Sheet01 R1 is now4.7k with updated explanation;
all nets unchanged and finalERC0. Exact passive DC-clamp thermal bound and
remaining gates are in [battery review](PCB_A_BATTERY_POWER_PATH_REVIEW.md).
Any earlier100-ohm/D3 HOLD observation refers to the preceding baseline,
not current native R1. No physical relay/footprint is frozen by this change.

Date: 2026-10-08. Scope: source-only electrical review of Sheets 01-04 and 06, with related connector and monitoring boundaries. Candidates below are **not selected purchase parts**. No native schematic, footprint, rating, firmware, hardware or manufacturing change is made by this review.

## Evidence and result

Reviewed `PCB/_mcp_repairs_20261008/local-wires-after.xml`, the current native project under `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/`, local custom symbols, power budget, control architecture, connector plan, requirements and build log. All 14 native files matched `local-wires-source-sha256.json` at this review's identity check. Netlist: 195 components, 135 nets; the supplied verification records zero ERC findings. There are 192 board-included components, of which 176 have no assigned footprint; this count includes DNP reservations and test points, not just populated purchase items.

Electrical review: FINDINGS. One confirmed device-rating annotation defect is D10; the other items below are identified selection, realization or qualification gaps. U3/U4/U5/U6/U9 symbol pin functions agree with the manufacturer documentation. Visual readability: NOT VERIFIED by this bounded component review; no new export or page inspection was performed here. The coordinator owns final root/child presentation verification.

## Confirmed source defects and incomplete realization

| Priority | Actual references | Finding and concrete closure |
| --- | --- | --- |
| P1 | D10, Sheet 06 | Native value says `1N5824 5A 40V`. The manufacturer identifies 1N5824 as **30 V, 5 A**, not 40 V. Correct the description if retaining it, or deliberately select a different diode after checking clamped input transients, loss, short-circuit duty and package. This is a wrong annotation, not proof that a 30 V diode necessarily fails the present battery application. [Microchip product](https://www.microchip.com/en-us/product/1N5824-Rectifier), [family datasheet](https://ww1.microchip.com/downloads/aemdocuments/documents/HRDS/ProductDocuments/DataSheets/1n5823-25.pdf). |
| P1 | K1/L1, K3/L2, K5/L3 | Each contact uses a two-terminal SPST switch; each coil is a separate inductor excluded from BOM and board. Exclusions prevent duplicate purchases, but leave physical coil pads absent from the board representation. Replace each pair with one exact relay reference containing contact and coil units, verified terminal numbers and one footprint. Quantities: one K1, one K3, one K5; **zero separately purchased L1-L3**. K4/K6 self-hold contacts are absent in the current approved topology. |
| P1 | R45, RSH3, RSH4, MOD1-MOD3 | R45 remains `TBD_OVLO_TOP`; Orin/USB shunts remain generic `R_Shunt`; converter symbols are logical boundaries, not verified module pinouts. These are confirmed unfinished items, not ERC connection defects. Fill the actual values/part evidence and module interface drawing before layout commitment. |
| P1 | F8 and USB branch | F8 is DNP even though MOD3/U9 and monitoring are drawn. The branch is not an energizable populated design until the complete branch and its protection are qualified. Resolve BOM population coherently; do not silently populate only F8. |

## Native fuse references: use these identities

Historical requirements use different reference numbers. The mapping below comes from current pin-to-net membership and prevents protecting or purchasing the wrong branch. Values remain provisional.

| Native ref | Historical ref | Actual protected path | Drawn value |
| --- | --- | --- | --- |
| F1 | F0 | J1 positive -> PACK_FUSED_POS, ahead of master contact | 30 A MIDI |
| F2 | F0A | PACK_FUSED_POS -> MAIN_CTRL_FUSED_POS, ahead of K1 | 1 A |
| F3 | F1 | SYS_BUS_POS -> DRIVE_FUSED_POS -> K3 | 15 A |
| F4 | F2 | SYS_BUS_POS -> MOD1 arm converter input | 7.5 A |
| F5 | F3 | Arm shunt output -> ARM_PWR_OUT_POS/J3 | 7.5 A |
| F6 | F4 | SYS_BUS_POS -> MOD2 Orin converter input | 15 A |
| F7 | F5 | SYS_BUS_POS -> U3 logic converter input | 3 A |
| F8 | F6 | SYS_BUS_POS -> MOD3 USB converter input | 5 A, DNP |
| F9 | F7 | SYS_BUS_POS -> safety/monitoring feed and J9 emergency loops | 2 A |

F1/F2 are upstream of the system-bus shunt; system-bus current monitoring does not include the F2 master-control branch. Keep fuse element, holder, studs/terminals and fastening hardware as explicit assembly items with quantities; one two-pin fuse symbol does not describe that complete assembly.

## High-impact candidate shortlist and decision gates

| Path | Evidence-backed candidate | Status and reason |
| --- | --- | --- |
| F1 main element | Littelfuse **0498030.M**, 30 A MIDI, M5 two-hole version | Candidate only. Manufacturer gives 32 V DC and 2 kA interruption rating; match prospective pack fault current, BMS action, temperature derating and time-current curve. At 65 C the published typical allowed load for a 30 A element is 24 A, so `30 A` is not an unconditional continuous-load allowance. Mechanical holder/busbar and PCB mounting still unresolved. [MIDI datasheet](https://www.littelfuse.com/assetdocs/midi-32v-bolt-down-series-data-sheet?assetguid=b55e8034-180d-40f6-a0a7-bebc2d4a94f5). |
| F3/F6 and remaining blade-fuse holders | Littelfuse **178.6165.0001/.0002**, ATO-FLR four-pin-terminal variants | Candidate only; select packaging suffix deliberately. Four-pin version is rated 22.5 A continuous, 30 A maximum; one-pin-terminal variant is only 11 A continuous and is unsuitable as an assumed 15 A continuous holder. Map all parallel terminal legs of each contact to the correct fuse-side net and check exact hole pattern, copper, extraction clearance and solder process. The current datasheet says 32 V; do not use the older drawing's 80 V text as the system rating. [Current holder datasheet](https://www.littelfuse.com/assetdocs/ato-flr-datasheet?assetguid=bef6771d-7ae2-4b18-8f55-8cde6402100a), [dimension drawing](https://www.littelfuse.com/assetdocs/1786165?assetguid=8044f5c2-ee81-46f8-8b17-a6b53163d395). |
| F2-F9 fuse elements | Littelfuse **287 ATOF** family at the drawn currents, e.g. 0287015 package variant for F3/F6 | Candidate family only, no suffix or current frozen. Check each actual conductor and load envelope against derated curves; F5 protects the 7.5 V servo harness, not MOD1 input. [Current ATOF datasheet](https://www.littelfuse.com/assetdocs/littelfuse_datasheet_287_atof_r2.7.pdf?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40). |
| J1 battery entry | AMASS **XT60PW-F/M** PCB horizontal family, or the already allowed strain-relieved XT60 pigtail | Candidate only. Manufacturer lists **35 A maximum at up to 85 K rise**, not a generic 60 A continuous PCB connector. Select mating sex from the installed battery plug and shield live contacts; verify actual +/− moulding, board-view orientation and drawing before assigning J1.1=positive/J1.2=return. Mechanical mating force must not be carried solely by solder joints. [Manufacturer page](https://www.china-amass.com/biao/289.html). |
| K1/K3/K5 | Panasonic **CB1a-T-P-12V** PCB, sealed 1-Form-A | Candidate for comparison, not selected. Published coil: 103 ohm, 117 mA at 12 V; usable 10-16 V. Contact rating is 40 A at 14 V **resistive**, minimum load 1 A at 14 V. This does not establish capacitive converter inrush, motor interruption, reliability at light arm load or switching at 14.6 V. Terminal drawing and suppressed-release behavior still need verification. [Exact manufacturer product](https://na.industrial.panasonic.com/products/relays-contactors/mechanical-power-relays/series/2822/model/2975). |
| MOD3 USB module | Pololu **D42V110F5**, item 5671 | Research shortlist candidate only. Exact page gives 5 V +/-3%, typical 8-15 A continuous depending on conditions, 31.8 x 43.2 x 9 mm and four M2 mounting holes. It was `Rationed (Active and Preferred)` with backorders allowed when checked; no available quantity verified. Verify pack-range thermal curves and enclosure temperature, then 40 W load/step/startup performance. Its VIN/GND/VOUT/PG/PFM/ENA/ENB interface is not the current generic MOD3 four-pin physical geometry. [Manufacturer page and drawings](https://www.pololu.com/product/5671). |

Pololu D24V90F5 is **not selected as an assured 8 A solution**: its page gives typical continuous current between 4 and 8 A, with thermal dependence and rationed supply. D24V150F5 is also older and supply constrained; its manufacturer directs new designs toward D42V110Fx. These checks narrow research without approving a substitution. [D24V90F5](https://www.pololu.com/product/2866), [D24V150F5](https://www.pololu.com/product/2881).

No MOD2 is nominated until the actual Orin carrier part number, permitted input range, connector/polarity and adapter label are known. If 19 V is required, a buck-only module cannot raise a 4S LiFePO4 pack to it; qualify a boost or buck-boost module for at least the existing 75 W continuous/90 W transient targets, at the minimum loaded pack voltage. Do not substitute a 24 V module or treat OS/CAD naming as electrical identity.

MOD1 remains the retained XL4016-based module, with the existing below-5-A provisional sustained ceiling. IC current capability is not module capability. Record board revision, inductor/diode/capacitor markings, adjustment-lock method, pad/terminal layout, dimensions, mounting and heatsink attachment before assigning a footprint. Current [XLSEMI datasheet](https://www.xlsemi.com/datasheet/XL4016-EN.pdf) cannot establish the unidentified module's pinout or cooling.

### Relay-candidate budget consequence

Using the candidate's room-temperature 103-ohm resistance and the requirements' 14.6 V full-charge target gives about **0.142 A / 2.07 W per coil**. Three simultaneously energized coils use about 6.21 W before LEDs/clamps, already above the current 5 W aggregate safety/control allowance. This is a conditional calculation, not measured demand: K1 contributes about 2.07 W through F2, while K3+K5 contribute about 4.14 W through F9. Re-itemize those branches after selection; do not count all coils solely on F9. Include cold-coil tolerance and full charge in the worst case.

## Existing protected-regulator pin and value review

| Device | Verified current pin-to-net mapping | Remaining decision |
| --- | --- | --- |
| U3 LM2596S-5 | 1 VIN=F7 output; 2 switching node=L4/D10 cathode; 3 GND=PACK_NEG; 4 FB=LOGIC_5V; 5 ON/OFF=PACK_NEG. Assigned TO-263-5_TabPin3 has leads 1-5 and tab numbered 3. | Map is consistent. Exact orderable suffix, tab thermal land and regulation under protected-branch startup remain unqualified. [TI datasheet](https://www.ti.com/lit/ds/symlink/lm2596.pdf). |
| U4 AP2112K-3.3 | 1 VIN and 3 EN=LOGIC_5V; 2 GND=PACK_NEG; 4 NC; 5 VOUT=LOGIC_3V3. Assigned SOT-23-5 has pads 1-5. | Mapping consistent with SOT25. Select exact AP2112K-3.3 order code; qualify C16/C17 effective 1 uF after bias/tolerance. At the reserved 100 mA, nominal dissipation is 0.17 W; 600 mA would be about 1.02 W and is not the design reservation. PCB-A monitor 3.3 V must remain distinct from PCB-B local 3.3 V. [Manufacturer datasheet](https://www.diodes.com/datasheet/download/AP2112.pdf). |
| U5/U6 TPS2553DBVR-1 | 1 IN and 3 active-high EN=LOGIC_5V; 2 GND; 4 FAULT intentionally NC; 5 ILIM=resistor to ground; 6 OUT=PCB_B_5V_PROT/PANEL_5V_PROT. SOT-23-6 pads 1-6 agree. | TI Table 2 with 1% resistors gives R32 26.1k: **0.908/0.989/1.081 A min/typ/max**; R34 37.4k: **0.630/0.696/0.771 A**. These exceed the 0.67 A PCB-B and 0.50 A panel allocations at minimum thresholds, but startup/voltage-drop/short coordination remains open. `-1` is latch-off: with EN tied high, STM reset cannot selectively recover U5/U6. Define a safe supply-cycle service procedure or explicitly review another design; fault outputs presently provide no diagnostics. [TI datasheet, pin table and Table 2](https://www.ti.com/lit/ds/symlink/tps2553-1.pdf). |
| U9 TPS259480LYWPR | 1 EN/UVLO; 2 OVLO; 3 SPLYGD NC; 4 FLT; 5/12 IN=USB_5V; 6/11 OUT=HUB_SWITCH_OUT_POS; 7 DVDT=C32; 8 GND; 9 ILM=R42; 10 ITIMER NC. | Matches YWP **12-ball PowerWCSP**, not a leaded 12-pin footprint. ITIMER open is permitted for fastest overcurrent response. R42=806 ohm gives about **6.00 A nominal** from 4834/R; it does not promise an 8 A hub output. R43/R44 imply about **4.488 V nominal UVLO rising**. R45 blocks completion of OVLO. Reconcile hub demand/tolerance, C32=10nF inrush with actual load capacitance, latch-off recovery via Q6, local fault pull-up on PCB-B and shunt drop. [Current TI Rev. D datasheet](https://www.ti.com/lit/ds/symlink/tps25948.pdf). |

The U9 6 A limit is not a contradiction by itself: the converter's combined hub/auxiliary target is 8 A, while branches need individual limits. The auxiliary J7 path is still a reservation; independently protect it before population. Do not raise R42's current setting to match a converter title without qualifying the hub, harness, switch thermal path and simultaneous branch loading.

### Passive and suppression closure

- U3: C12=680uF/25V, C14=220uF/16V, L4=33uH/Isat>=4.5A and D10 are provisional specifications without exact purchase parts or footprints. Select capacitor ripple-current and allowed ESR range, not merely capacitance; exceptionally low output ESR can affect stability. Check hot DCR and saturation at overload/current-limit corners, beyond normal 2 A ripple. Preserve the short input/switch/diode/return loop and output feedback placement. The current D10 polarity is correct. [TI LM2596 design guidance](https://www.ti.com/lit/ds/symlink/lm2596.pdf).
- Q1/Q2/Q4 candidate NVRGS055N06CLT1G has manufacturer **1 gate / 2 source / 3 drain**, matching the generic symbols. Its 60 V VDS and +/-20 V VGS do not select coil suppressors. For D4/D7, require coil energy, clamp tolerance and battery maximum plus clamp/overshoot below transistor limits, while meeting release time. D1's simple flyback diode can prolong master release; evaluate it separately. [onsemi datasheet](https://www.onsemi.com/download/data-sheet/pdf/nvrgs055n06cl-d.pdf).
- D3/R1 deserves explicit dissipation sizing: using 14.6 V and an ideal 12 V clamp gives about 26 mA, 0.068 W in R1 and 0.312 W in D3 before tolerance. D5/D8 feed through 4.7k and have much smaller nominal clamp current; do not assign all three identical small zener power ratings by assumption.
- D2 is a bidirectional bus-TVS placeholder; no series reverse-polarity protective element is present between J1 and the downstream path. Resolve keyed-harness/reverse-fault policy and actual TVS standoff/clamp/pulse rating, converter/capacitor limits and fuse clearing. An `18 V TVS` label does not specify maximum clamp voltage or qualify sustained regeneration/BMS disconnect.
- K2/RPRE1 remain DNP, with no completed controlled precharge sequence. Determine total downstream capacitance and hot-plug current; if precharge is required, calculate resistor pulse energy from 0.5*C*V^2 and define contact sequencing/bypass behavior before adding it.

## Concrete evidence still needed before footprint freeze

| Evidence packet | Parts affected | Required record |
| --- | --- | --- |
| Installed battery and input harness | J1/F1/K1/RSH1 | Pack/BMS model and continuous/peak/cutoff ratings; confirmed voltage window, wire material/gauge/length and mating sex; prospective fault-current basis; simultaneous drive+compute+arm input envelope. Do not use advertised 3C or shaft-power markings as electrical proof. |
| Load/startup records under separately authorized supervision | F3/F4/F5/F6/F8, K1/K3/K5, MOD1-MOD3 | Sustained and transient current with durations; input/output voltage droop; converter startup into actual capacitive loads; installed-arm behavior on power restoration. No deliberate actuator stall proposed. |
| Relay and mushroom realization | K1/L1,K3/L2,K5/L3,D1/D4/D7,J9 | Exact part/terminal drawing, two positive-opening NC power-loop contacts plus appropriate auxiliary contact, low-current contact capability, cold/hot coil current and dropout; load-specific make/break and weld response. Status contact is not proof of opened power contacts. |
| Converter/hub/carrier identity | MOD1-MOD3,J3/J4/J6,U9 | Nameplates/revisions, rated input and output range, physical drawings, cooling assumptions; selected hub total/per-port capability, upstream VBUS backfeed path and USB-versus-servo power paths. U9 only blocks reverse current in its own supply path. |
| Protection corners and shunts | U5/U6/U9,R45,RSH1-RSH4 | Worst-case trip/UVLO/OVLO and acceptable load voltage; startup capacitance/ESR; service recovery; resistor tolerance; shunt pulse/thermal/drop and Kelvin routing. Current selections are main1mOhm, arm5mOhm, Orin10mOhm, USB5mOhm; calibration and hot/peak qualification remain. |
| Mechanical/component assembly | All layout-critical parts | Exact maker/order code, one BOM entry per physical relay, populated/DNP state, hole/ball pattern, +/− and pin-1 orientation, body/courtyard/height, fastening/strain relief, thermal land and qualified copper path. Module logical pin numbers must be replaced by actual terminal drawings. |

Safely completed here: actual fuse-reference reconciliation, high-impact research shortlist, native pin audit, footprint pad-number checks and identified evidence gates. Layout, rating freeze, purchasing and hardware tests remain open. Select candidates only after those gates; source-only ERC does not settle them.

## Checks run and limitations

- `git status --short --untracked-files=all`: inspected existing dirty/untracked work; preserved it.
- PowerShell XML component/pin/net audit: PASS extraction, 195 components/135 nets; L1-L3 exclusions and F8 DNP verified.
- PowerShell `Get-FileHash` comparison against `local-wires-source-sha256.json`: PASS all 14 files at review check, before coordinator's presentation edits.
- Assigned KiCad 9.0 TO-263-5_TabPin3, SOT-23-5 and SOT-23-6 pad-number inspection: PASS numbering. This is not a complete package-dimensional/assembly signoff.
- `git diff --no-index --check -- NUL PCB/PCB_A_PART_SELECTION_REVIEW.md`: PASS; document encoding and the coil/current-limit/UVLO arithmetic also checked.
- `python agent_harness/software/validate_context_memory.py`: FAIL, recorded snapshots differ from current role/skill/native/docs sources. Current relevant contracts and task sources were read; no snapshot or policy was rewritten. The role's old 24-ERC checkpoint is superseded by the verified current baseline.
- No new ERC/DRC, simulation, live diagnostic, converter energization, motion or acceptance test was run for this review. Manufacturer product status is a dated research observation; no inventory reservation or purchase was made.
