# MOD2 Orin daughtercard — implemented audit candidate

2026-10-12. Embedded-hardware specialist; authorized writes only inside this packet. Parent owns canonical/native PCB-A and shared docs. No parent files changed, 19 V resistor selected, purchase, runtime or hardware action. Existing concurrent work preserved.

## Outcome and deliverables

Actual editable standalone KiCad9 candidate: [Orin_12V_Daughtercard_DRAFT.kicad_sch](Orin_12V_Daughtercard_DRAFT.kicad_sch), with matching `.kicad_pro`, local `Orin_Candidates.kicad_sym`, `sym-lib-table`, `fp-lib-table` and the exact copied Phoenix header footprint. [Final native render](orin-candidate.png), [module close-up](orin-module-close.png), exported [XML](orin-candidate.xml), [ERC](orin-erc.json) and [assertion result](orin-verification.json) are included.

**Source circuit and nominal raw footprint PASS; fresh schematic visual gate PASS for this one candidate sheet. Physical fit/process HOLD.** Ten electrical components have assigned footprints. The native70x95mm two-layer placement draft contains14footprints/40pads (including four board-only NPTH mounting holes), five named nets and zero tracks/vias/zones. Fresh DRC:0placement violations,0schematic-parity findings,27unconnected. No routing, fabrication release, physical fit or installed-carrier compatibility is claimed.

Editable board: [Orin_12V_Daughtercard_DRAFT.kicad_pcb](Orin_12V_Daughtercard_DRAFT.kicad_pcb). Fresh [native placement preview](orin-board-preview.png), [board assertion result](orin-board-verification.json) and [DRC](orin-board-drc.json). Primary corrected only native enable-net encoding, two top-hole reference positions, four explicit mechanical-only board flags and one drawing-note position to clear the connector reference. Every electrical pad/net and footprint position is preserved. Byte-identical native/table/library files promoted to the new [standalone project](../AMR_Orin_Converter/Orin_12V_Daughtercard_DRAFT.kicad_pro); this packet remains the evidence/backups location.

`build_orin_candidate.py` emits an apply_patch packet; it never writes native files. Fresh-create mode refuses existing targets. `--emit-review-patch` emits explicit context-matching repair proposals inside this folder only. All candidate native authoring/repairs used apply_patch. `verify_orin_candidate.py` is read-only and asserts exact component/net membership, selected parts, default trim/enable and header-copy identity.

## Four-node PCB-A boundary and raw module circuit

Two daughtercard headers1720796 / two external mates1777833. Logical J1/J2 pin numbers are connector **design polarity**, not factory voltage assignments. The six solder legs group as three pads per potential; do not use generic two-pad lands or confuse raw-module numbers with the four boundary nodes.

| PCB-A MOD2 logical pin | Daughtercard endpoint | Raw U1 connection |
| --- | --- | --- |
| 1 ORIN_CONV_FUSED_POS | J1.1 VIN_FUSED | U1.1 VIN+ plus C1/C2/C3 positive |
| 2 PACK_NEG | J1.2 COMMON_RETURN | U1.2 VIN- |
| 3 ORIN_CONV_OUT_POS | J2.1 VOUT_12V | U1.6 VOUT+ plus C4/C5/C6 positive |
| 4 PACK_NEG | J2.2 COMMON_RETURN | U1.4 VOUT- |

U1.2 and.4 join locally in the common return; all capacitor negative terminals connect there. U1.3 negative enable connects through **fitted R1=0 ohm** to local return. U1.5 trim is **intentional NC/open**, giving nominal12 V; no19 V trim resistor or controllable GPIO introduced. The suffix has no separate sense terminal. Compute power follows fused main supply and stays independent of actuator emergency cuts. The parent retains downstream shunt/protection; no remote compensation or bypass feed.

Populate F6 upstream on PCB-A; no new daughtercard bypass fuse path. Existing Eaton ATM15 A meets the maker's fast-blow/max25 A type/numeric screen, not whole-system inrush/fault coordination. Mates, ferrules, distinct IN/OUT coding and mechanically supported harnesses remain assembly items outside this ten-component board BOM. Identical uncoded plugs can cross-mate unsafe voltages.

## Local support parts implemented

| Ref | Exact candidate | Nominal package / connection |
| --- | --- | --- |
| U1 | TDK I1C2W010A120V-001-R | Makerrev6 recommended TOP-view6-pin nominal land assigned; finished drill/joint/fit HOLD |
| J1/J2 | Phoenix1720796 | Verified nominal six-leg header copy; source packet2012 drawing/sample caveat retained |
| C1 | Nichicon UPW1H221MPD6,220 uF50 V | Radial10x20 mm /5 mm pitch; VIN_FUSED to return |
| C2/C3 | TDK C3225X7R2A106K250AC,10 uF100 V X7R | Two1210 positions at raw input, not remote parent capacitance |
| C4 | Nichicon UPW1H331MPD,330 uF50 V | Radial10x20 mm /5 mm pitch; VOUT_12V to return |
| C5/C6 | Same TDK10 uF100 V | Two1210 positions at raw output |
| R1 | Yageo RC0603JR-070RL,0 ohm | 0603 populated enable-to-return link; no user control |

[Nichicon primary UPW catalog](https://www.nichicon.co.jp/english/series_items/catalog_pdf/e-upw.pdf),CAT8100N,p1/p4, confirms both bulk parts:1.03 Arms at105 C/100 kHz, maximum impedance0.090 ohm at20 C/100 kHz,0.180 ohm at-10 C. Initial capacitance tolerance±20% at20 C/120 Hz. Lead diameter0.6 mm and pitch5 mm for10 mm body. These are component limits, not measured converter capacitor currents. The candidate's bulk output initially264–396 uF alone lies inside the100–3000 uF module load-capacitance window; carrier/parent/cable-attached capacitance must be counted before connection. Do not extrapolate initial tolerance to full lifetime/temperature without the catalog conditions.

Two MLCC positions provide nominal margin, **not a guaranteed effective20 uF**. DC-bias/temperature/aging, ESR interaction, ripple division, heating and transient response remain qualification tasks. The maker's typical ripple setup uses330 uF plus22 uF ceramic; our2x10 uF is not proof of that measured configuration or its waveform limits. R1 current is only the local enable input, not load current.

## Primary electrical and mechanical evidence

[TDK full specification](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i1c_spec.pdf),**June8,2026 rev6**, web-readable39 pages. Relevant sections:p2 suffix options,p3 application,p4 mechanical/pin table,p5 input/fuse,p8 electrical,p13–14 thermal,p35–37 thermal/enable/trim.9–36 V operating input covers the10–14.7 V design envelope. -001 is negative enable/default3.68 mm tails.12 V overall tolerance±4% =>11.52–12.48 V, not merely initial25 C accuracy. Typical efficiency95% at12 V input/12 V output/full load is not a guaranteed minimum at the AMR load. Maker enable specifies no external voltage source; ground when unused. This source establishes the circuit, not an inspected raw pad pattern.

**Drawing-access blocker resolved:** Kartik supplied the actual PDF. Byte-identical packet copy `i1c-user-supplied-spec.pdf`, SHA25618597efafaf3754a0d6f5de6b0cdd84cc4bea05e5fac6a403474ea615a56046d, is June8,2026rev6/39pages. Primary and independent reviewer inspected the rendered recommended TOP-view pattern onp4. Earlier failed downloads/HTML are not the footprint evidence. The separately shown module-bottom drawing must not be treated as the top-view land.

Nominal raw pin coordinates inmm, datum pin3=(0,0):1VIN+=(0,12.70),2VIN-=(0,7.62),3EN_N=(0,0),4VOUT-=(20.32,0),5TRIM=(20.32,10.16),6VOUT+=(20.32,20.32). The26.42x26.42x10.2mm body is represented nominally from(-3,-3) to(23.42,23.42); coarse datum/body tolerances remain a sample-fit check. Pins are1.02+/-0.10mm with default3.68mm tails. **1.6mm drill and3mm pad are engineering proposals, not maker-prescribed hole/annulus dimensions.** Hole finish, annulus, solder joint, current and sample fit remain HOLD. No invented copper keepout: maker calls for a ground plane beneath the module.

The board has four proposed M3 NPTH positions(4,4),(66,4),(4,91),(66,91), explicitly mechanical-only. Header origins(12,15)/(46,15); U1 raw3 datum(24.79,52.79). The70x95mm two-layer1.6mm board is placement staging only, not an ampacity/stackup or final enclosure allocation. Harness forces must not be supported by raw module pins. Routing will need close input/output bypass parts, solid common return beneath U1, short quiet enable return and qualified power copper.

## Power/thermal and carrier holds

At nominal12V the conservative5A Orin planning screen is **60W**, not a hardware current limiter: F6 is an input fuse and no5A output-limiter circuit is introduced. The recorded63W assembly allocation needs5.25A nominal,75W needs6.25A,90W needs7.5A; at worst11.52V these need5.469/6.510/7.813A. Those budgets do not close at the5A planning screen. Branch/shunt/header/harness/copper hot ampacity and calibration must be resolved; do not raise fuse/current ratings or populate19V to hide the gap. Module10A catalog capability is not delivered branch ampacity.

Rendered/inspected makerp13/14/35 now establish the exacti1C2W010A120 reference curves and test conditions:12Vin/12Vout curve has a10A plateau to approximately85C ambient in the specified natural-convection0.3m/s setup. This is not sealed still-air performance. The conduction curve's roughly8.5A to110C case uses85C ambient conditions; it is not a60C-air assembly rating. The maker fixture uses12.7mm opposing-board gap, vertical airflow and actual module hotspot measurement. Do not multiply/interpolate these conditions into an untested assembly. Local60C air is not case temperature. Copper, cold/hot inrush, temperature, total capacitance, startup/overshoot and loss-of-airflow qualification remain separate. Exact installed carrier input maximum/polarity is unqualified: **keep Orin disconnected**, even from this12V default.

## Exact source-only checks

- `python agent_harness/software/validate_context_memory.py`: FAIL on preexisting changed snapshots. Relevant current role/skill/brief/handoff/circuit sources refreshed; hashes not rebased.
- `python build_orin_candidate.py --emit-patch` / approved packet application: created isolated native candidate only. `--emit-review-patch` repaired pin-name crowding; no circuit topology change.
- KiCad9.0.6 `sch export netlist --format kicadxml`: PASS.10 components/5 nets; exact raw/connector/cap/enable/NC membership asserted.
- `sch erc --format json --severity-all`: **0 violations** after standalone project registered local tables. Earlier five library-resolution warnings resolved by `.kicad_pro`; not ignored/excluded.
- `sch export svg`: PASS. Final SVG rendered through PyMuPDF toPNG. Full page and U1 close-up visually reviewed: no remaining pin-name overlap or polarity ambiguity; one sheet reviewed only.
- `python verify_orin_candidate.py`: PASS; exact header source copy,10assigned footprints, six nominal raw TOP-view pad coordinates/drills and exact circuit membership verified.
- KiCad bundledPython `pcbnew.FootprintLoad`: PASS for local header copy;8 pads =six active solder legs(1x3/2x3) plus2NPTH. This checks parsing/identity, not physical fit or current rating.
- `python -m py_compile build_orin_candidate.py verify_orin_candidate.py`: PASS. No robot software/runtime.

CLI emitted denied user-config/registry-write warnings under sandbox, but exports/reports were produced and checked. No global permissions/configuration changed. `pcb drc --format json --schematic-parity`:0violations/0parity/27unconnected, without exclusions. `verify_orin_board.py`: PASS exact allowed before/after changes, all32electrical pads (plus8NPTH), five nets, raw pad geometry, mechanical flags and70x95mm outline centerlines. Initial checker incorrectly included Edge.Cuts stroke in dimensions; repaired checker only, not board outline. Fresh native schematic/board SVGs were rendered and inspected separately from ERC/DRC. Simulation, current/thermal, physical fit and hardware: NOT RUN; routing NOT STARTED. Final independent review is recorded in the coordinator packet.

Final source SHA256f8fbb5d6b3cfd289ced3c0082a02e3b548ed43cf7d193bdd8d712fc2751f1c65; XML53256c2f8bbb9fa31c06100bf77cabe74efa7e5b738e6629a80320077ff254a0; board25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9. These identify source-only evidence, not fabrication readiness.
