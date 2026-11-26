# PCB-A bounded circuit choices — 2026-10-10

Electrical specialist analysis and native-edit packet. Primary owns native files and shared documents; this file is the specialist's only write target. These are concrete source design choices, not purchasing, fabrication or hardware qualification. Preserve independent hardwired NC drive/arm loops, floating auxiliary NO/EOL, automatic actuator POWER restoration and fresh UI MOTION permission.

## Recommended implementation batch

| References / interface | Selected source choice | Native action |
| --- | --- | --- |
| D4/D7 | Littelfuse SMAJ24CA, bidirectional, SMA DO-214AC | Replace TBD values; retain existing across-coil topology, no ordinary flyback substitution. |
| Q2/Q4 | Nexperia PMV280ENEA,115, 100 V, SOT-23, G1/S2/D3 | Replace 60 V candidates, same logical pin mapping. |
| Q1 | Retain onsemi NVRGS055N06CLT1G | Main relay has D1 ordinary flyback; no need to change this driver merely for commonality. |
| D1 | Vishay SS16-E3/61T, SMA DO-214AC | Assign selected value; cathode MAIN_CTRL_FUSED_POS, anode K1_COIL_LOW. |
| D3/D5/D8 | Nexperia BZT52H-C12,115, SOD123F | Assign selected value; retain gate-to-source polarity and 4.7k feeds. This selects a part, not an exact 12 V clamp at sub-5mA. |
| R1/R5/R12 | Vishay CRCW12064K70FKEAHP, 4.7k1%, 1206 high-power | Preserve resistance; choose0.75W P70 parts with the manufacturer's thermal-layout condition, avoiding generic0.125W assignment. |
| Emergency operator | IDEC XW1E-BV412MR, also shown by USA as XW1E-BV412M-R | Replace provisional ABB assembly in off-board notes. 22mm hole, 40mm red nonilluminated mushroom, two NC + one NO, screw terminal/cover. No extra physical control. |
| R63 and remote PCB-C EOL | 470 ohm, 1%, each | Replace 10k values together. EOL remains physically at panel, parallel to floating NO, not populated on PCB-A. |
| U11 | TI TLV803EA30DBZR | Replace A29 with A30: 3.08 V nominal falling threshold, same GND1/RESET2/VDD3. Do not invent an A31 part. |
| U13 / C36 (new) | TI SN74LVC1G17DBVR / 100nF | Add Schmitt buffer, SOT23-5. Pin1 NC, pin2 A, pin3 GND, pin4 Y, pin5 VCC. Decouple to PACK_NEG; powered from LOGIC_3V3. |
| R68 | 100k, 1% | Replace 3.6k; see buffer routing below. |
| Q12/U12 | Retain PMV20XNE / VOS617A-4T | Buffer removes direct comparator-to-ultralow-threshold-MOSFET connection. Retain PCB-B local receiver bias and local 2.2k pull-down contract. |

Buffer routing: U10.1/U10.7, U11.2 and R68.2 remain AUX_HEALTHY_NODE; add U13.2 there. Move R60.1 **and R71.1** to new AUX_HEALTHY_DRIVE = U13.4. Keeping R71/Q13 base loading on AUX_HEALTHY_NODE would defeat the weak-pull-up change. All other endpoint nets remain unchanged. This is a functional source edit requiring netlist review and a fresh Sheet07 visual review, not a cosmetic annotation.

Primary sources, retrieved 2026-10-10: [SMAJ data](https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d), [PMV280ENEA](https://assets.nexperia.com/documents/data-sheet/PMV280ENEA.pdf), [SS16](https://www.vishay.com/docs/88746/ss12.pdf), [gate zener](https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf), [exact IDEC assembly](https://www.idec.com/en-eu/switches-indicator-lights/switches-pushbuttons/emergency-stop-switches/xw-22mm-estop/xw1e-bv412mr), [IDEC XA/XW contact data](https://eu.idec.com/idec-eu/en_EU/medias/XA-XW-features-EU.pdf?context=bWFzdGVyfHJvb3R8NjEwOTcxMnxhcHBsaWNhdGlvbi9wZGZ8aDU3L2hlOC85NTExMjQ2NjkyMzgyL1hBLVhXLWZlYXR1cmVzLUVVLnBkZnw2OWY3MDM2MGQ5NDdiMTE4ZWJhNWU1OGM4NTk4NjU1ZThiYWZhNTA1MWUyNTc0NmFmZjkwYzY4YTI0ZDUyMWM1), [TLV803E](https://www.ti.com/lit/ds/symlink/tlv803e.pdf), [SN74LVC1G17 RevY](https://www.ti.com/lit/ds/symlink/sn74lvc1g17.pdf), [TLV1702](https://www.ti.com/lit/ds/symlink/tlv1702.pdf), [PMV20XNE](https://assets.nexperia.com/documents/data-sheet/PMV20XNE.pdf), [VOS617A](https://www.vishay.com/docs/83497/vos617a.pdf).

## Static suppression and gate screens

SMAJ24CA has 24V standoff, 26.7–29.5V breakdown at1mA, maximum38.9V clamp at10.3A under the specified pulse. Its reverse clamp is above the Panasonic >=24V zener recommendation reference; this is a rational faster-release design choice, not proof that this TVS exactly reproduces Panasonic's illustrated network or qualifies installed release time. At the provisional14.7V normal supply, supply+catalog clamp =53.6V: 46.4V below the new100V driver rating. With the old60V driver this was only6.4V, before hot shift and overshoot. Do not use the100V rating as permission for arbitrary transient energy or avalanche.

Each CP coil at225ohm minus10%,20C draws72.593mA at14.7V. PMV280ENEA maximum432mohm at4.5V gate/25C gives2.277mW conduction. Its10V gate/175C maximum1.078ohm is a separate test condition; do not transfer that guaranteed hot figure to an unproved gate voltage. Unknown cold winding resistance and hot pickup remain physical qualification inputs.

For any passive DC gate clamp and4.7k minus1%: maximum normal feed-resistor power is14.7^2/4653=46.441mW; maximum clamp power is14.7^2/(4*4653)=11.610mW, independent of assuming an exact low-current zener voltage. BZT52H-C12's 11.4–12.7V specification is at5mA/25C; do not claim it operates at exactly12V here. Its8V reverse leakage is specified0.1uA at25C, supporting a normal gate substantially above the4.5V MOSFET characterization point under the stated10V source scenario; temperature/leakage remains to check.

NC-opening remains a different stress path: coil-positive may swing negative, injecting through R5/R12 and the forward gate clamp. At38.9V reference excursion and4653ohm, ignoring the forward clamp drop conservatively gives8.360mA and325.212mW in each feed resistor. Therefore **do not assign generic0.125W gate-feed resistors merely from the46mW normal screen**. Selected CRCW12064K70FKEAHP has0.75W P70 and200V operating-voltage reference; its0.75W rating requires assembled thermal resistance<=110K/W and permitted film temperature<=155C. At325.2mW that condition gives35.8C reference rise, well below155C from60C ambient. This closes the part choice with an explicit layout condition, not actual overshoot/repetitive qualification. [Manufacturer CRCW-HP20043,17-Mar-2026](https://www.vishay.com/docs/20043/crcwhpe3.pdf). The current lack of coil inductance means E=0.5*L*I^2 is a model, not an energy bound. For the20C current above it is2.635mJ per henry per CP coil.

## Emergency contacts and window margins

IDEC uses gold-on-silver crossbar contacts, with minimum applicable-load reference5V/1mA or3V/5mA. NC loop normal voltage10–14.7V and approximately44–73mA meets the lower-load reference screen. The catalog's125V DC-13 reference0.22A also exceeds the53.6V/73mA room-reference opening screen. This is a selection comparison, not actual inductive endurance or overshoot evidence. Check cold current and the exact assembled product revision before physical release.

For auxiliary NO, U11's3.08V threshold at±2% gives falling3.0184–3.1416V; maximum rising with1.5% hysteresis is approximately3.1887V. Require LOGIC_3V3 normal minimum above that rising corner; a3.3V±5% assumption is insufficient for guaranteed startup. AP2112 exact tolerance/load/temperature must establish the actual rail. Below the valid threshold status is invalid, not evidence that the contact has adequate wetting voltage.

With470ohm1% feed, closed-NO current at3.0184V and maximum resistance474.7ohm is6.359mA, exceeding the5mA reference. At3.366V/max-plus2%-rail and minimum465.3ohm it is7.234mA; feed power is24.35mW. Released470ohm EOL midpoint is0.495–0.505 of rail. Existing10k/20k/10k1% reference ladder produces lower0.24627–0.25377 and upper0.74623–0.75373. The released midpoint is at least0.24123rail from the nearest threshold, about728mV at3.0184V, before offset/leakage/harness allowances. TLV1702 full-temperature input offset is±5.5mV: the divider window has ample static margin. Cable-open tends high; closed NO/cable-short tends low. Any resistance that mimics the valid EOL remains an undiagnosed failure; the circuit does not prove power-contact opening.

Remote EOL470ohm and R63 should each be at least0.125W and1%, with appropriate harness ESD/voltage rating. Reducing resistance raises contact current and improves immunity to small leakage, but cable leakage, protection/clamping, short-to-battery and EMC are still endpoint design/qualification tasks.

## Healthy buffer and brownout limits

Direct Q12 drive is not acceptable as a guaranteed logic conversion: PMV20XNE threshold minimum0.4V at25C is below TLV1702's stated worst saturation reference600mV. A2N7002P swap improves threshold but is rejected as a guaranteed-ON solution: its maximum RDSon is specified at5V/10V, not2.5–3.3V; those lower-voltage curves are typical.

At3V the new Schmitt input has falling threshold minimum0.89V and rising threshold maximum1.92V, giving a290mV falling margin over the600mV comparator reference. Its input leakage maximum5uA and101k pull-up lose505mV. Adding U11 open-drain350nA and two70nA comparator leakage references loses another49.5mV; node at3.0184V is approximately2.464V,541mV above1.92V. The comparator70nA is not established here as an all-temperature guaranteed maximum; this arithmetic is a static screen, not a full-temperature corner proof.

AtVCC3V buffer VOH minimum2.4V at16mA comfortably drives Q12, whose RDSon has a1.8V characterization; output loading is only the existing gate/pull-down and Q13 base branch. LOW loading is below100uA in nominal passive conditions, so buffer VOL<=0.1V (100uA test) provides a materially stronger MOSFET OFF drive. Check panel5V reverse leakage through Q13 when proving that LOW-load bound.

With100k pull-up, at0.7V the direct pull-up load is<=7.071uA; adding buffer5uA reference input leakage is approximately12.1uA, within U11's15uA POR test. At1.65V, buffer falling-threshold minimum0.35V exceeds U11's300mV LOW, under the stated sink conditions. **Buffer operation below1.65V is undefined; the entire swept-rail fail-low result is NOT proven.** Optocoupler forward-voltage/CTR temperature behavior, comparator unpowered leakage and cross-domain receiver behavior prevent converting this source improvement into a hardware fail-low qualification claim.

VOS617A-4 CTR160–320% is specified at5mA, VCE5V and25C; do not reuse it as a guaranteed all-temperature emitter-follower transfer function. Retain receiver bias from PCB-B local3.3V, mandatory local2.2k pull-down and the existing100k PCB-A pull-down. Nominal receiver current near3V is about1.39mA; LED current6–9mA provides a useful25C screen, but CTR at actual VCE and temperature requires separate evidence.

## Primary's shunt/USB choices

RSH3 WSK2512R0100FEA10mohm1%/1W and RSH4 WSK25125L000FEA5mohm1%/1W are the selected four-terminal Vishay parts, matching the existing Device:R_Shunt four-pin symbols. The earlier WSL candidates were two-terminal and are superseded. Use Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm: pad1 current-left, pad2 sense-left, pad3 sense-right, pad4 current-right; verify sense routing against the native symbol. Both values fall in the5–200mohm band with1.19mm termination dimension. At Orin5A:50mV/0.25W. At hub6A:30mV/0.18W. INA226 nominal±81.92mV differential range gives8.192A and16.384A respectively, before tolerance/calibration. Ratings are P70C and derate above70C; physical current path/temperature still matter. [Vishay WSK2512 30108](https://www.vishay.com/docs/30108/wsk2512.pdf).

R45=33.2k0.1% and R46=10k0.1% give TPS25948 OV rising nominal5.184V. With maker1.18–1.23V threshold and±0.1uA OVLO leakage, the resistor extreme screen is approximately5.0865–5.3251V. Thus5V±1% converter maximum5.05V can fit the lower screen, but this is NOT a guaranteed5.25V USB clamp. Retain6A-setting source scope; do not present it as delivered hub current or exact protection threshold. [TPS25948 RevD](https://www.ti.com/lit/ds/symlink/tps25948.pdf).

## Evidence and handoff

Current input exported native netlist: `PCB/_abb_estop_20261010/after.xml`, with192components/135nets source baseline from existing verification. Read current Sheets01/03/04/07 identities, circuit values and net membership plus switching/suppression, emergency selection, control architecture, connector plan, budget and issue register. No native file, shared doc, firmware or personal memory changed by this specialist.

Checks: `git status --short --untracked-files=all` inspected (extensive existing user changes); `python agent_harness/software/validate_context_memory.py` FAIL from existing changed-source snapshots, which were not rewritten. Current task sources inspected independently of those stale notes. Inline JavaScript enumerated ladder tolerances and reproduced static arithmetic above. No simulation, energization, hardware launch, physical measurements or motion performed. Whole-project native visual review and ERC for the new batch belong to primary after implementation; no visual PASS is claimed here.

Next handoff: primary implements the selected batch and serializes changed connector/panel notes, records selected-vs-qualified distinctions, checks the specific buffer net moves and values, exports complete-root netlist/ERC/BOM and fresh changed-sheet renders. Remaining physical gates are actual coil/contact waveforms, current/thermal limits, low-level contact reliability, short-to-battery/EMC, and full swept-supply healthy-status qualification. Firmware/software remains deferred and must enforce fresh motion permission before any operation of the revised hardware.

## Remaining-mounting handoff — bounded continuation 2026-10-10

Primary reports the earlier circuit batch integrated with final source/ERC/extension review passing. This continuation is analysis only: no native, shared-document, runtime or purchasing changes by this specialist. Current input `PCB/_design_completion_20261010/after.xml` SHA256 is `B27A3F45D057B870164165CE9D048BBC9272DD743810DE38C948BEF9C06E36CA`; K1/F1/RSH1/RSH2 have blank footprints at that checkpoint. Current physical-map/component-closure/battery/issue reports were inspected, not treated as evidence of assembled ampacity.

### Ready-to-integrate source selections

| Reference | Exact selection | Source change / boundary |
| --- | --- | --- |
| RSH1 | Bourns CSS4J-4026R-1L00F, 1mohm1%, TRUE four-terminal, 4026 | Replace provisional0.75mohm/100A75mV label with1mohm and selected MPN. New local manufacturer-pattern footprint proposed below. Current Rev01/26 lists8W at70C **terminal**, not ambient. Do not relabel it a100A continuous assembly. |
| RSH2 | Vishay WSK25125L000FEA, 5mohm1%, TRUE four-terminal1W P70 | Replace provisional3.75mohm/20A75mV label; use existing Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm, same as selected RSH4. No invented3.75mohm ordering code. |
| F1 element | Littelfuse0498030.M,30A MIDI32V DC,2kA interruption reference, two M5 holes | Retain30A provisional circuit rating, select exact element/datasheet metadata. This does not close holder, studs, board interface, fault coordination or operating envelope. `.M` is1000-piece manufacturer packaging, not a requirement to purchase that quantity. |

Primary evidence: [Bourns current CSS4J-4026 Rev01/26](https://www.bourns.com/docs/product-datasheets/css4j-4026.pdf), [Bourns exact1L00F material declaration](https://www.bourns.com/docs/Product-MDS/css4j-4026r_mds.pdf?sfvrsn=4), [Vishay WSK2512](https://www.vishay.com/docs/30108/wsk2512.pdf), [Littelfuse MIDI32V element drawing/ratings](https://www.littelfuse.com/assetdocs/midi-32v-bolt-down-series-data-sheet?assetguid=b55e8034-180d-40f6-a0a7-bebc2d4a94f5).

India sourcing lead only: [Mouser India CSS4J-4026R-1L00F](https://www.mouser.in/en/ProductDetail/Bourns/CSS4J-4026R-1L00F?qs=Uem7cGQRk%252BrMsvr8dze9Iw%3D%3D), order code652-CSS4J4026R1L00F, displayed minimum1/multiple1, cut tape,1232stock and INR199.41single when retrieved. It is a cached/public snapshot, not India warehouse or checkout confirmation. Its4W/two-terminal attribute table conflicts with the primary maker's current four-terminal drawing/8W terminal-temperature rating. Primary manufacturer evidence controls design; verify supplied revision/PCN before physical release. Screening at the older4W reference still gives ample continuous margin at30A; do not infer an unqualified uprating of purchased old stock.

### Exact footprint pad maps

RSH1 proposed project footprint `AMR_Power:R_Shunt_Bourns_CSS4J_4026_DRAFT`: use the manufacturer's recommended **hatched rectangular solder pads**, NOT the white L-shaped projecting metal-terminal outline. The specialist's initial message suggesting L-shaped copper was incorrect and is superseded here. Define origin midway between force pads, KiCad top-view down-positiveY, sense pads above force pads:

| Project pad | Function / native net | Centre mm | Copper X by Y mm |
| --- | --- | --- | --- |
| 1 | Force input / MASTER_CONTACT_OUT_POS | -4.025,0 | 2.55 by5.60 |
| 2 | Dedicated sense input / PACK_SHUNT_KELVIN_P | -4.025,-4.05 | 2.55 by0.90 |
| 3 | Dedicated sense output / PACK_SHUNT_KELVIN_N | 4.025,-4.05 | 2.55 by0.90 |
| 4 | Force output / SYS_BUS_POS | 4.025,0 | 2.55 by5.60 |

These are project numbers matching Device:R_Shunt, not manufacturer pin-number markings. OuterX10.60, inner force-pad gap5.50 gives each padX2.55. ForceY5.60, force/sense copper gap0.80 and totalY7.30 gives senseY0.90 and sense-centreY-4.05. Body10.06+/-0.25 by6.60+/-0.30mm;1mohm Hmax2.70mm. The dedicated sense arms explain the separate copper lands; do not bridge them to force lands with copper. Route narrow Kelvin traces from the sense-pad inner edges to R18/R19/INA226, away from the force flow. Copper, paste, solder-mask and courtyard details still need process/placement review. Fresh native assignment, KiCad parser/pad tests and visual inspection belong to primary.

RSH2 existing T1.19mm footprint: pad1 centre(-2.985,-0.635),2.29x2.03mm=current input ARM_RELAY_OUT_POS; pad2(-3.43,1.27),1.40x0.76=sense ARM_SHUNT_KELVIN_P; pad3(3.43,-1.27),1.40x0.76=sense ARM_SHUNT_KELVIN_N; pad4(2.985,0.635),2.29x2.03=current output ARM_SHUNT_OUT_POS. Do not swap sense and force routes or reuse the T2.21/T2.66 resistance-band footprints.

### Current, fullscale and thermal screens

| Screen | RSH1 new1mohm | RSH2 new5mohm |
| --- | --- | --- |
| Intended conservative continuous reference | Main24A:24mV/0.576W | Arm5A:25mV/0.125W |
| Fuse-nameplate current reference, NOT continuous approval | Main30A:30mV/0.900W | Arm7.5A:37.5mV/0.28125W |
| +1% resistance at that fuse current |30.3mV/0.909W |37.875mV/0.2840625W |
| Power-rating comparison at stated valid temperature |11.36% of current8W terminal70C reference;22.725% of older4W reference |28.406% of1W P70 reference |
| INA226 nominal differential fullscale,81.92mV/R |81.92A |16.384A |
| Fullscale with resistor1% only |81.109–82.747A |16.222–16.549A |
| Nominal shunt-voltage2.5uV LSB/current step |2.5mA |0.5mA |

Neither table sets the load envelope. The30A MIDI maker typical allowed load is24A at65C, already the conservative screen for proposed60C local air. The actual resistor terminal/board temperature can exceed ambient; do not equate60C local air with70C resistor terminals. At54A illustrative main demand the new shunt is2.916W nominal, still not battery/BMS54A approval. At60A the+1% shunt loss is3.636W; the fuse can take3–100seconds at200% rating. At90A the+1% loss is8.181W and a pulse/thermal check is necessary despite a nominal8W part. Fuse clearing/inrush and repeated pulses must be coordinated against the maker's pulse curves and the real fault envelope; generic short-time-overload test conditions are not arbitrary circuit approval. Arm15A loss is1.13625W at+1%R, above its1W continuous reference; F5 nominal7.5A does not guarantee immediate clearing or shunt survival.

Later firmware/software calibration must use0.001ohm and0.005ohm respectively and the corresponding chosen Current_LSB/calibration-register constants. Without this update, old0.75/3.75mohm conversion overreads both currents by4/3. Update native values, current-budget/monitor documentation and calibration contract now within primary ownership; actual firmware remains deferred. INA226 range is measurement range, never shunt/current-path ampacity. RSH1 still excludes the upstreamF2 master-control load.

### K1 and F1: physical choices not silently closed

K1 retain PanasonicACB36101/CB1a-T-P-12V. The existing primary drawing and saved visual were re-inspected: top-view pads30COM(0,0),87NO(-17.9,0),86coil-plus(-9.5,-8.4),85coil-low(-9.5,8.4). No87a for FormA. Maker openings are2.6x1.4mm for30/85/86 and1.4x2.6 for87, with stated+/-0.1mm pattern tolerance; body26x22x25mm. A nominal2.6x1.4 oval drill does NOT reproduce the rectangle's corners.

A declared engineering alternative is a **3.2mm finished circular hole, guaranteed minimum3.1mm**, which geometrically circumscribes the worst rectangular opening2.7x1.5mm (diagonal3.088mm). This is an optional DRAFT geometry, NOT the manufacturer's recommended opening or a qualified solder joint; it deliberately increases clearance and changes annuli/solder filling. Do not assign it as fabrication-ready. The existing exact rectangular-opening process can alternatively be agreed with the fabricator. Contact pads30/87 need reviewed solid current lands and assembled solder/barrel/busbar paths; coil pads85/86 do not need the same load current. Pad-copper dimensions and bodyY registration have not been fully anchored, so no exact complete K1 footprint release follows from this continuation. It needs a fabrication/joint decision and drawing/sample closure, not a new human operational-mode choice. [Panasonic primary CB drawing, retained current evidence](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf).

F1 MIDI element is electrically nonpolar: projectpad1=PACK_RAW_POS, pad2=PACK_FUSED_POS. Its maker M5 version has30mm bolt pitch,5.5mm element holes,41mm overall length; these are **fuse-element** dimensions, not a ready PCB-holder footprint. Maker element torque4.5Nm+/-1Nm applies to the specified M5 fastening arrangement, not an unsupported FR4 clamp stack. Do not turn two bare PCB holes into a qualified MIDI assembly.

If primary chooses the already permitted harness/chassis realization, a complete mounting lead is Littelfuse04980903ZXT holder, with M5 studs/washers/hexnuts and A/D protective cover, mounting tabs for M6 holes, fuse sold separately. Current maker series reference150A continuous/58V exceeds the intended30A selection but does not qualify this harness. Its actual mounting-hole positions and cable exits still require the exact dimension drawing; it is not a solder-on PCB footprint. Use separate assembly BOM items and an explicit off-board representation, not fake electrical PCB pads. This is an optional physical-architecture decision for primary, not automatically implemented here. [Maker holder series data](https://www.littelfuse.cn/assetdocs/midi-498-datasheet?assetguid=5a3ddf39-419e-44c6-91bf-270e6a6d560b). The upstream battery-to-F1 segment remains outsideF1 protection; place the fuse close to the entry, protect against chafe/strain/shorts and isolate live metal. Unknown stackup/copper, ring terminals, conductors, supports, solder joints and BMS prospective fault current prevent a complete main-path ampacity or interruption claim.

Checks for this continuation: current XML component/net extraction inspected; existing library pads inspected; maker Bourns p2 render `main-shunt-land.png` visually inspected and PDF vector/text geometry queried read-only; existing Panasonic CB p7/cb-pattern images inspected. Inline arithmetic reproduced the listed screens. `python agent_harness/software/validate_context_memory.py` still FAILS existing stale snapshots; no hashes rewritten. No new ERC/DRC/whole-schematic visual PASS or hardware evidence claimed by this specialist. Primary owns integration and independent extension checks.

Carry-forward clarification from primary's completed review: auxiliary NO open-contact voltage is the EOL midpoint, approximately1.5–1.7V, NOT the full3.018V rail. Its closed current exceeds5mA but open voltage remains below IDEC's3V/5mA reference; earlier rail arithmetic does not qualify low-level contact switching. Retain the current canonical minimum-load qualification hold.
