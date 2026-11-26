# MOD2/MOD3 supported converter adapter handoff

2026-10-10. Electrical specialist source-design packet. Primary owns canonical
native KiCad/shared documents. This packet contains candidates, not a routed
daughtercard, fabrication release, physical rating or authority to energize.
Keep MOD1 REES52 RS1884 XL4016E1 support module unchanged.

## Ready-to-integrate PCB-A boundary

Assign both MOD2 and MOD3 the candidate
`Converter_Candidates.pretty/Converter_Adapter_2xPhoenix1720796_4Node_DRAFT.kicad_mod`.
It represents TWO PCB-A Phoenix1720796 power headers, not the TDK module.
A separate supported converter daughtercard connects by two short paired power
harnesses. Do not portray it as a plug-in raw-module footprint.

Reuse the connector specialist's [verified six-leg land](connectors.md).
Phoenix [1720796 header](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796)
and [1777833 screw-flanged cable plug](https://www.phoenixcontact.com/en-us/products/pcb-plug-pc-5-2-stf1-762-1777833)
each have nominal32A ratings. This exceeds proposed10A MOD2 input and8A MOD3 output
screens, but hot assembled derating, copper and harness limits remain separate.
Do not multiply rating by three solder legs. At a0.4mohm published contact
resistance,10A gives40mW/contact; this is a nominal-loss screen, not hot proof.

| Existing logical pin | PCB-A net MOD2 | PCB-A net MOD3 | Physical boundary |
| --- | --- | --- | --- |
| 1 input+ | ORIN_CONV_FUSED_POS | USB_AUX_FUSED_POS | IN header design pole1, three pads |
| 2 input- | PACK_NEG | PACK_NEG | IN header design pole2, three pads |
| 3 output+ | ORIN_CONV_OUT_POS | USB_5V | OUT header design pole1, three pads relabeled3 |
| 4 output- | PACK_NEG | PACK_NEG | OUT header design pole2, three pads relabeled4 |
| MOD2.5/.6 | intentionalNC | not present | no physical pads; not raw EN/TRIM |

Top view coordinates in mm, +Y toward connector mouth. IN header rear-row
origin(0,0); OUT origin(34,0). Pads1=(0,0/5.08/7.62),2=(7.62,0/5.08/7.62),
3=(34,0/5.08/7.62),4=(41.62,0/5.08/7.62). PTH holes1.3mm,
engineering-default pads2.1mm. Four NPTH3.2mm=(-8.06,10.42),(15.68,10.42),
(25.94,10.42),(49.68,10.42). Overall body envelope65.34x29.25mm;
courtyard X[-12.46,54.08],Y[-2.43,28.02]. Pin polarity is OUR design marking,
not a Phoenix factory polarity claim. Mirror-aware harness maps must follow it.

Use the same two headers/plugs on each daughtercard, with IN+/- and OUT+/-
permanently marked. Use separate coded input/output mating positions; identical
uncoded plugs could put battery voltage onto the USB or compute output.
This packet does not invent a coding-key MPN. Harness lengths50-100mm per
pair are engineering allocation, not measured installation lengths. Use
2.5mm2 flexible copper with appropriate ferrules as a starting specification;
bundling, insulation temperature and fuse clearing still need qualification.
No live plugging/unplugging. Preserve source fuses and service switching.

## Raw-module symbols and complete local circuits

`Converter_Raw_Candidates.kicad_sym` provides the exact suffix-specific raw
symbols. Raw symbol pin numbers must NOT replace the four logical boundary
numbers. Modules are non-isolated: join input/output minus locally in a solid
ground plane, with a quiet local trim return.

| Module | Raw maker pin map | Required local connections |
| --- | --- | --- |
| MOD2 I1C2W010A120V-001-R | 1 VIN+,2 VIN-/GND,3 ON/OFF,4 VOUT-/GND,5 TRIM,6 VOUT+ | IN+->1; IN-->2; OUT+->6; OUT-->4; pin3->localGND via populated0ohm; pin5 open for12V |
| MOD3 I6A24014A033V-001-R | 1 VIN+,2 ON/OFF,3 VIN-/GND,4 VOUT-/GND,6 TRIM,7 SENSE+,8 VOUT+ | IN+->1; IN-->3; OUT+->8; OUT-->4; pin2->localGND via populated0ohm; pin7->8 locally;4.47k from6 to4 |

Both selected -001 variants use negative enable. Local ground means ON whenever
their fused main supply exists; open enable means OFF. This preserves compute/
USB power during emergency actuator cuts. No additional physical controls.
Do not connect enable directly to STM/Orin GPIO or add a3.3V pull-up:
i1C enable can generate15V and i6A up to input maximum; their specified external
switch must sink1mA below0.25V with leakage<=10uA. A local0ohm fulfills the static
ON choice without relying on MCU boot state. USB service OFF remains U9, not
raw module enable. No optional power-good/sync/sequence pins exist on the
selected standard i6A suffix. Sources: maker
[i1C full specification](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i1c_spec.pdf)
and [i6A full specification](https://product.tdk.com/en/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i6a14a_spec.pdf).

MOD2 has a DNP19V fixed trim resistor position from pin5 to pin4, default open12V.
For19V, Rup=30100/(19-12)-1620=2680ohm; standard2.67k0.1% gives19.0163V
nominal,19.0120-19.0207V from external resistor tolerance alone. Use0603,
0.1%,<=25ppm/K; do not infer module precision from this resistor. Default12V
is11.52-12.48V under the maker's overall±4% envelope;19V approximately18.25-19.78V.
Do not populate19V merely because it is a90W planning scenario. Carrier input
identity/allowed voltage remains a documented commissioning hold.

MOD3 Rup=(0.6*36500)/(5-0.6)-511=4466.27ohm.4.47k0.1% gives4.99671V,
approximately4.9928-5.0007V from external resistor tolerance alone.
Maker's own5V trim table selects4.47k. TRIM open returns the module's nominal
3.3V, not a suitable USB5V failover. Raw SENSE+ stays at raw VOUT+; do NOT sense
past U9, shunt or harness and compensate away the protection boundary.

Populate the following local support parts on the daughtercard, not merely
remote PCB-A capacitance. Capacitor placement/polarity are part of the circuit.

| Daughtercard refs | Selected source-design parts | Connections/package |
| --- | --- | --- |
| MOD2 CIN_B | UPW1H221MPD6,220uF50V,10x20mm | +raw1/-raw2; radial10mm/P5 |
| MOD2 CIN_HF | 2x C3225X7R2A106K250AC,10uF100V X7R each | raw1-2,1210 nearest module |
| MOD2 COUT_B | UPW1H331MPD,330uF50V,10x20mm | +raw6/-raw4; radial10mm/P5 |
| MOD2 COUT_HF | 2x C3225X7R2A106K250AC,10uF100V X7R each | raw6-4,1210 nearest module |
| MOD3 CIN_B | UPW1H101MPD,100uF50V,8x11.5mm | +raw1/-raw3; radial8mm/P3.5 |
| MOD3 CIN_HF | C3225X7R2A106K250AC,10uF100V X7R | raw1-3,1210 |
| MOD3 COUT_HF | C3225X7R1H226M250AC,22uF50V X7R | raw8-4,1210 |
| MOD3 COUT_FAST | 0.1uF50V X7R0603 | raw8-4, nearest pins |

[UPW manufacturer](https://www.nichicon.co.jp/english/series_items/catalog_pdf/e-upw.pdf):
input220 part1.03Arms/0.090ohm max100kHz impedance, output330 part1.03Arms/
0.090ohm,100 input part0.485Arms/0.234ohm, at stated maker conditions.
These are component limits, not known converter capacitor currents.
[TDK10uF](https://product.tdk.com/en/search/capacitor/ceramic/mlcc/info?part_no=C3225X7R2A106K250AC)
and [TDK22uF](https://product.tdk.com/en/search/capacitor/ceramic/mlcc/info?part_no=C3225X7R1H226M250AC)
confirm orderable codes/packages; effective capacitance at DC bias/tolerance/
temperature must be checked. Two10uF positions are deliberate margin/adjustment
capacity, not a guaranteed effective20uF. MOD2 bulk alone264-396uF at±20%
satisfies its100-3000uF load-capacitance range before any carrier capacitance;
total attached load capacitance must still remain below maximum.
MOD3 allows0-2000uF total output capacitance. Maker
[i1C evaluation manual](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/pwr-acc/instruction_manual/i1c-evk_apl.pdf)
supports local MLCC/bulk/ground layout and
[i6A evaluation manual](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/pwr-acc/instruction_manual/i6a-001-evk_apl.pdf)
supports local100uF input plus10uF ceramic. Ripple, ESR interactions, cap heating
and EMC are not source-closed by these selections.

## Fuses and conservative static screens

Retain existing F6 EatonATM15A and F8 EatonATM5A. Primary's source-only
population correction is appropriate: populate F8 in the intended assembly,
because it is the sole selected MOD3 input feed. A DNP F8 supplies nothing;
do not connect another feed around it. This is not permission to energize.
i1C requires external input
fast-blow<=25A in currentrev6; i6A specifies normal-blow<=30A. The
[Eaton ATM maker datasheet](https://www.eaton.com/content/dam/eaton/products/electrical-circuit-protection/fuses/data-sheets/bus-ele-ds-2048-atm-series.pdf)
identifies ATM as fast-acting32V/1kA. F6 therefore meets the numeric/type screen,
not complete safety coordination. F8's5A value is below the maximum; its
fast-acting curve/inrush suitability versus TDK's normal-blow terminology is
not independently certified here. The battery prospective short current and
actual cold/hot start capacitance remain fuse-coordination inputs.

At assumed90% efficiency (engineering budget, NOT datasheet guaranteed minimum):
MOD2 90W needs10A at10Vin,11.11A at9Vin; MOD3 6A/5V needs3.33A at10Vin,
8A reserve needs4.44A. Existing5A F8 offers limited hot/inrush reserve for8A;
the existing6A switch limit is retained. Do not call8A continuous-qualified.
i6A detailed operating range starts at10V despite9V catalog shorthand; use10V
as the assured startup/operation design floor here. MOD2's90W at12V is7.5A:
it exceeds the existing5A Orin branch screen. The12V default therefore does not
carry an implicit90W authorization or connector/copper/shunt thermal closure.

## USB voltage hold — do not widen protection blindly

Maker i6A overall tolerance±4% allows approximately4.797-5.197V for this trim.
Existing U9 minimum OVLO about5.087V can therefore turn off a correctly
in-tolerance module. Precise external trim does NOT make the module5V±1%.
Preserve R45=33.2k/R46=10k and6A setting. Do not raise OVLO simply to accommodate
the converter; actual hub maximum input is not established. This adapter closes
connectivity/part choice, not guaranteed USB tolerance. Later selected-unit
trim/load/temperature/ripple evidence, or a separately justified precision
converter substitution, is required before qualifying the USB rail. Cable/shunt/
switch drop also consumes the low-voltage margin.

## Mechanical allocation and explicit raw-land hold

The same four-node PCB-A interface candidate can also represent MOD1's supported
external XL4016 assembly, preserving its existing four logical power pins. It
does not establish the REES52 module's raw terminal or mounting geometry.
Each populated PCB-A interface requires TWO1720796 headers and TWO1777833 cable
mates in its assembly BOM, plus the separately supported external assembly and
harness. A two-header daughtercard implementation adds another TWO headers and
TWO mates per card; do not count a generic MOD MPN as all these physical parts.

Reserve each separate daughtercard70x95mm (engineering allocation, not TDK
outline), supported on fourM3 holes at(4,4),(66,4),(4,91),(66,91).
Initial local header origins(12,15) and(46,15); raw module center approximately
(35,63). Reserve30mm above card for module/capacitors and12mm below for solder
tails/insulated standoffs, with separate harness insertion/service clearance.
Do not force converter current or harness loads through the raw-module pins as
mechanical supports for an unsupported floating board. This envelope fits
nominal module/header bodies; final daughtercard/component routing, fasteners,
bend clearance, airflow and collision review remain separate.

Raw i1C body26.42x26.42mm,10.2mm high, six1.02±0.10mm pins,3.68mm default tails.
Raw i6A33.0x22.9mm, conservatively reserve12.7mm high; two1.57mm power pins and
five1.02mm signal/return pins for standard suffix,3.68mm default tails.
Exact TOP-view hole patterns are required. i1C makerp4 and i6A makerp5
contain the necessary geometry, but this pass could not retrieve/render their
actual images: maker downloads403, local Mouser copy wasHTML notPDF, web
screenshot failed. Do NOT invent ambiguous coordinates from extracted
20.32/7.62/12.70 labels. No raw-module land file is claimed ready.
Authorized copy [i1C Mouser manufacturer PDF](https://www.mouser.com/pdfDocs/i1c_spec.pdf)
is revision3, geometryp4, currentrev6 electrical governs.
[i6A EMEA maker catalog](https://www.emea.lambda.tdk.com/uk/KB/i6A-Datasheet.pdf)
geometryp2; current fullspecv4p4/p5 is preferable.
Next bounded owner action: obtain readable maker pin-pattern images, compare
current revision, then draft/parse/render raw footprints and complete two
daughtercard projects. No user model/photo decision is needed for these fixed
maker parts. This is a remaining evidence task, not a reason to assign a fake
raw footprint.

## Exact checks

- Current role/skill/readability/brief/handoff refreshed; dirty work preserved.
  Context-memory validator FAIL on existing snapshot source differences; not rebased.
- KiCad9 bundledPython `pcbnew.FootprintLoad`: PASS adapter candidate;
 16 physical pads =12 active legs across4 logical IDs +4 NPTH; positions and
 drills inspected in output. Raw symbol files have exact6/7 pin sets.
- KiCad CLI9 symbol SVG export: PASS, both raw symbols parsed/exported to
 temporary files (31846/36073bytes); registry access warnings did not prevent
 export. Symbol visual rendering NOT VERIFIED; no native schematic drawn.
- No canonical schematic/netlist/ERC/DRC, daughtercard layout, rendered native
 schematic or actual hardware validation in this specialist packet.
- Parent integration should preserve original194-component/137-net connectivity,
 updating only adapter metadata/footprints and intended support projects.
 No claim that the child support components already exist in PCB-A BOM.
