# Converter implementation recipe — staged handoff 2026-10-30

Electrical recipe only; this writer owns no CAD. Canonical root and child sheets were inspected through Konnect. Sole schematic writer allocates new reference designators and performs all native edits. Symbolic names below are unique functional identities, not final annotation requests. No hardware action is authorized by this document.

## 2026-11-02 superseding implementation notes

The current saved USB implementation uses **two**, rather than four,
GRM32ER71E226KE15L 22 uF capacitors: C59/C60 retained, C61/C62 removed from
schematic and PCB. TI RevB section 7.2.2.3 and its 5 V/500 kHz reference support
approximately 35 uF typical effective capacitance for this pair. The old
four-part/70 uF calculation below records the previous recipe. All other USB
capacitor functions, U9 and load/protection settings remain unchanged.
[Current calculation and source evidence](../_mod3_caps_3d_20261102/capacitors/implementation.md).
The Orin boost stage below was separately superseded by the protected direct-feed
design on 31 October; it is not the current main-board circuit. Physical
transient, current, thermal and manufacturing qualification remain open.

## Review disposition

Both converter recipes below are ready for native schematic translation. This is a prototype design handoff; placement, routing, fabrication release and power-up are separate decisions.

### Precision resistor cost correction — approved 2026-10-30

Use **Yageo RT0805BRD07...L, 0.1%, ±25 ppm/°C, 125 mW, 0805** for every precision resistor specified below. All former premium 5 ppm TNPU selections are superseded. Values, pin connectivity and `Resistor_SMD:R_0805_2012Metric` stay unchanged except for the explicitly approved OVP upper pair: **150 kΩ + 2.49 kΩ replaces 152 kΩ + 499 Ω**. Its total changes from 152.499 kΩ to 152.490 kΩ; nominal cutoff changes from 19.49988 V to **19.4988 V**, only −1.08 mV. Two resistor positions are retained.

| Value | Exact selected Yageo MPN | Quantity across both converters | India catalog evidence / indicative unit price |
|---|---|---:|---|
| 10 kΩ | RT0805BRD0710KL | 5 | [Mouser India](https://www.mouser.in/en/ProductDetail/YAGEO/RT0805BRD0710KL), ₹9.55 at 1 |
| 73.2 kΩ | RT0805BRD0773K2L | 1 | [Mouser India](https://www.mouser.in/en/ProductDetail/YAGEO/RT0805BRD0773K2L), ₹9.32 at 1 |
| 180 kΩ | RT0805BRD07180KL | 1 | [DigiKey India](https://www.digikey.in/en/products/detail/yageo/RT0805BRD07180KL/6616995), ₹9.45 at 1 |
| 140 kΩ | RT0805BRD07140KL | 2 | [DigiKey India catalog cross-reference](https://www.digikey.in/en/products/detail/panasonic-industry/ERA-6AEB1403V/3074957) explicitly lists this exact substitute at ₹9.51; direct part catalog also confirmed |
| 150 kΩ | RT0805BRD07150KL | 1 | [DigiKey India](https://www.digikey.in/en/products/detail/yageo/RT0805BRD07150KL/1075611), ₹9.56 at 1; [element14 India](https://in.element14.com/yageo/rt0805brd07150kl/res-150k-0-1-0-125w-0805-thin/dp/3496720) ₹6.90 at minimum 10 |
| 2.49 kΩ | RT0805BRD072K49L | 1 | [DigiKey India catalog cross-reference](https://www.digikey.in/en/products/detail/vishay/MCU08050D2491BP500/462331) explicitly lists this exact substitute at ₹9.51; [element14 India catalog](https://in.element14.com/c/passive-components/resistors-fixed-value/chip-smd-resistors?brand=yageo&resistance=2.49kohm), order4014068, confirms the selected MPN/specification |
| 4.7 kΩ | RT0805BRD074K7L | 1 | [Mouser India](https://www.mouser.in/en/ProductDetail/YAGEO/RT0805BRD074K7L), ₹9.32 at 1; [DigiKey India](https://www.digikey.in/en/products/detail/yageo/RT0805BRD074K7L/5139367) ₹9.56 at 1 |

The twelve fitted precision resistors total approximately **₹114** using these indicative single-quantity/catalog prices, before tax/freight. This is approximately ₹1.3–1.7k below twelve resistors at the reviewer's ₹120–154 each. It is a fitted-BOM comparison, not a checkout quote or allocation of stock. Use cut tape rather than a chargeable custom reel; minimum quantities and stock vary. Manufacturer technology, power/TCR and ordering-code basis are documented in the [Yageo RT family datasheet, manufacturer document hosted by Mouser](https://www.mouser.com/ds/2/447/PYu-RT_1-to-0.05_RoHS_L_5-533672.pdf).

**Temperature arithmetic:** with each resistor at the provisional 60 °C local environment and 25 °C reference, ±25 ppm/°C adds ±0.0875% per leg. Opposite-sign drift adds approximately ±0.175% ratio uncertainty, beyond the initial ±0.1% per resistor. A conservative bound is ±0.1875% per resistor, without assuming matched tracking. The 150 kΩ + 2.49 kΩ series upper pair is bounded by the same fractional tolerance because both constituent resistors meet it.

For the Orin OVP divider, comparator reference 1.176–1.224 V, ±150 nA input leakage and these resistor bounds give approximately **19.019–19.982 V static cutoff at 60 °C**. This leaves very little upper margin to 20 V; it is **not a guaranteed limit across every temperature, lifetime drift or dynamic fault**. The existing carrier-input/OV nuisance and dynamic-cutoff holds remain. Normal Orin regulation with a ±1% reference and the same resistor bound is approximately **18.743–19.258 V**, so it still overlaps the minimum OV cutoff. ILIM including resistor drift gives approximately **3.555–4.106 A**, below the provisional 4.2 A connector budget. Long-term drift, PCB thermal gradients and self-heating beyond the stated 60 °C screen are not included. These arithmetic bounds replace any implication that a 25 °C-only divider calculation covers temperature.

| Branch | Selected circuit | Output basis | Preserved interface |
|---|---|---|---|
| USB | TPS56837RPAR, 500 kHz, 3.3 µH | 4.992 V nominal; 8 A converter reserve, existing 4.6 A allocation | Existing U9 protection, Q6 control and STM request/fault paths |
| Orin | LM51551DSSR boost, 249.6 kHz, 6.8 µH; TPS26630RGER output isolation | 19 V provisional; 75 W core sizing, 63 W load allocation | Existing F6, RSH3 and INA226 monitor interfaces; normally on with main power |

Independent source review found no blocking pin/function error in the recipes. A numerical check recomputed boost switching frequency, 9.787 A operating peak, 3.558–4.102 A eFuse current-limit bounds and 19.4988 V nominal OV cutoff. The CS filter's added slope ramp and the COMP return were corrected after review. Exact custom lands and the diode/MOSFET physical pin maps still require native readback.

The Orin carrier input specification remains unknown. Static OV tolerance overlaps the boost's upper normal-voltage tolerance, so nuisance disconnection remains possible; dynamic OV cutoff is not a guaranteed 20 V ceiling. The output eFuse controls carrier charging and forward faults, but not the boost's upstream passive capacitor precharge. Source impedance, fuse/relay inrush stress, carrier input capacitance, loop stability, reverse supply paths and operation at the provisional 60 °C local environment remain qualification holds. These holds do not authorize powering the board.

## Stage1: USB5V/8A buck — ready for schematic translation

Use TPS56837RPAR, retaining existing MOD3 input/output hierarchical nets. F8 → USB_AUX_FUSED_POS → new buck → USB_5V → existing U9 → RSH4 → J6. Keep U9/Q6/R43–49 control, STM USB_HUB_OFF_REQ and fault feedback exactly as currently connected. No e-stop connection or runtime power-mode change. Current sheet09 contains MOD3,C56–64,R91–95 and a PWR_FLAG; no MOD3_OV node was found. Q7 is a Sheet07 status driver and is untouched.

Primary [TI TPS56837 datasheet, RevB](https://www.ti.com/lit/ds/symlink/tps56837.pdf), pin table4-1, MODE table6-1,5V8A reference/table7-2, packageRPA0010A. This recipe follows the500kHz/3.3uH reference combination; 8A is converter reserve, current4.6A allocation and existing nominal6A U9 are unchanged.

### IC net-to-pad mapping

| Pad | Name | Exact connection |
|---:|---|---|
|1|EN|USB_EN node;100k from fused VIN to EN;27.4k from EN to AGND. Approximately2.4–3.2V at11–14.6V. Never tie directly to battery: EN absolute limit6V.|
|2|FB|USB_FB; upper73.2k from USB_5V to FB, lower10.0k FB→AGND;150pF across upper resistor.|
|3|AGND|Quiet analogue return, joined to PGND/commonPACK_NEG at regulator ground connection; no current-carrying split through a thin trace.|
|4|PG|Explicit no-connect; do not create an unrequested inter-board signal.|
|5|SS|47nF X7R to AGND, manufacturer reference value.|
|6|SW|Only inductor input and bootstrap capacitor lower terminal; keep compact.|
|7|BOOT|100nF X7R to SW; optional0R serieslink to boot capacitor as on TI reference.|
|8|VIN|USB_AUX_FUSED_POS and local input capacitors.|
|9|PGND|PACK_NEG power return; wide copper/thermal vias.|
|10|MODE|30.1k1% to AGND:500kHz/high-current MODE. The9.6A typical setting is valley-current limit, not a9.6A delivered-load promise.|

The RPA HotRod package has **10 pad numbers and no generic exposed ground pad**. KiCad stock searches returned no TPS56837 symbol or RPA0010 footprint. Create/import exact maker-derived RPA0010A land/symbol through Konnect and independently compare all10 pad numbers and shapes with TI package drawing pp31–33. Do not substitute the stock2x2mm RPU0010 or a generic3x3 QFN. No fabricated stock symbol ID is provided.

### Selected prototype parts and connections

| Functional part | Value / exact MPN | Footprint / wiring |
|---|---|---|
|Buck|TPS56837RPAR|Exact custom RPA0010A above; keep MOD3 reference if sole writer chooses.|
|USB_L|3.3uH,Würth744325330|Manufacturer WE-HCI1050 land,10.1mm nominal body; custom land if no exact stock candidate. SW→L→USB_5V. [Maker drawing](https://www.we-online.com/components/products/datasheet/744325330.pdf).|
|Input bulk|100uF50V UPW1H101MPD|RetainC56, radialD8/P3.5; positiveVIN,negativePGND.|
|Input HF|2×10uF50V GRM32ER71H106KA12L|RetainC57/C58,1210,VIN→PGND besideIC. Add100nF50V C0805C104K5RACTU0805 atVIN.|
|Output bank|4×22uF25V GRM32ER71E226KE15L|C59–C62 become these1210 parts. USB_5V→PGND; no electrolytic output bank added. Same TI-referenced capacitor avoids an unquantified substitution in effectiveC.|
|Bootstrap|100nF50V C0805C104K5RACTU|C63 may be reused/rewired BOOT→SW;0805. R95 may become0R CRCW08050000Z0EA. Remove oldRBOOT/RBOOTmodule connections.|
|Feed-forward|150pF50V C0G C0805C151J5GACTU|ChangeC64;USB_5V→FB across upperR.|
|Feedback upper|73.2k0.1% RT0805BRD0773K2L|ChangeR91;USB_5V→FB.|
|Feedback lower|10k0.1% RT0805BRD0710KL|ChangeR93;FB→AGND. Remove obsolete249RseriesR92 and its orphanwire/net.|
|MODE|30.1k1% CRCW080530K1FKEA|ChangeR94;MODE→AGND.|
|SS|47nF50V X7R C0805C473K5RACTU|New0805;SS→AGND.|
|EN upper/lower|100k CRCW0805100KFKEA;27.4k CRCW080527K4FKEA|0805 VIN→EN and EN→AGND. Normally ON with main power; not MCU/e-stop controlled.|

All0805 chip resistors use `Resistor_SMD:R_0805_2012Metric`; MLCC footprints as above. Manufacturer/MPN metadata must follow new selections, not old TPSM package names. Exact availability/quantity is not claimed for passive MPNs in this recipe.

### Calculated screen and preserved protection

Nominal output0.6×(1+73.2/10)=4.992V. Inductor nominal ripple at14.6V/500kHz is1.99App; at8A peak≈9.0A, at4.6A peak≈5.60A. Including−20% inductance ripple≈2.49App and8A peak≈9.25A. Maker744325330 specifies5.9mohm DCR,15A typical30%-drop saturation,12A50K-rise reference current; use its load-bias curve because current reducesL. At8A DCRloss≈0.38W at20C resistance, higher whenhot. Datasheet reference MOSFET conduction screen at8A is≈0.85W with room-temperatureRDS; switching/hot losses additional. These are prototype placement calculations, not60C qualification.

Four chosen22uF parts provide about70uF effective at5V using TI's35uF/two reference, before worst-case temperature/tolerance. Within TI's documented1–10part output-bank range; min effectiveC must be verified from manufacturer curves in final analysis. Nominal input ceramic RMS demand is near4A at8Aoutput andVIN≈10V; distribute input caps besideVIN/PGND.

Existing U9 TPS259480LYWPR already supplies OVLO/disconnection, current/inrush and reverse-current protection plus faultlatch/control. ItsR45=33.2k/R46=10k nominal5.184Vtrip has previously calculated5.087–5.325V static extrema. Keep that network for this migration; **no guaranteed5.25V clamp is asserted** and normalconverter/ripple versus minimumtrip margin remains a qualificationhold. TPS56837's own125%OVP is not a precisionUSB-overvoltage guard. Do not invent an existing independent MOD3_OV supervisor, bypass U9, or alter Q6 truth table to hide this hold.

Placement recipe: inputceramics touchVIN8/PGND9; shortSW6→L andBOOT7loop; output bank immediatelyafterL;FBdivider atFB2 withquietKelvinVOUTsample awayfromSW;MODE/SSbesideIC; groundreturnKelvin betweenAGND3/PGND9. Reserve roughly15×25mm forL/core/caps before whole-boardfit. Makerfour-layer thermal-layout basis must be respected; board fabricationspec remains independently gated.

## Stage2: Orin19V/75W boost and isolation

Completed prototype recipe for schematic translation below. Scope is an electrically complete circuit with explicit unqualified ratings. **Core sized for75W; protected output conservatively current-limited to about67W at the lower current-limit corner.** Existing63W load allocation is retained. No90W delivered-output claim. Current900-13767-0000-000 identification is an Orin module identifier, not a carrier electrical input specification. Retain19V and carrier-qualification HOLD rather than silently assume a carrier model.

### Power path and named nodes

`F6 existing output ORIN_CONV_FUSED_POS → BOOST_IN → ORIN_L → ORIN_SW → rectifier → ORIN_RAW_19V → TPS26630RGER → existing ORIN_CONV_OUT_POS → RSH3 → ORIN_PWR_POS/carrier`.

BOOST_IN is electrically the existing F6 fused node; PACK_NEG remains common. Raw converter feedback samples **ORIN_RAW_19V before the eFuse**, never the disconnected output. All existing root/Sheet06/monitor interfaces downstream retain their names and ownership. Normally ON with main power; no MCU/e-stop control of this compute branch. F6, RSH3 and its Kelvin/INA226 interfaces remain intact. No loose module or daughtercard connectors are introduced.

### Boost controller pin-to-net recipe

Use **LM51551DSSR**, exact12pinDSS WSON3x2mm with manufacturer exposed AGND pad. Custom symbol/land required: Konnect stock search found noLM5155. Pin numbers from [TI LM51551 primary datasheet, RevE](https://www.ti.com/lit/gpn/LM51551), Table7-1. The writer must map the exposed pad explicitly (13 in the new symbol/footprint), and compare geometry with exact DSS0012 drawing; no genericWSON is assumed suitable.

| Pad | Function | Connection |
|---:|---|---|
|1|BIAS|BOOST_IN through10ohm;100nF50V plus1uF25V from BIAS toPGND. This resistor is bias filtering only and is NOT in the power path.|
|2|VCC|1uF25V plus100nF50V toPGND atIC; no external load. Gate drive uses internalVCC regulator.|
|3|GATE|4.7ohm series to ORIN_Q gate.100k gate-to-source pulldown at MOSFET.|
|4|PGND|PACK_NEG at sense resistor lower Kelvin/star point.|
|5|CS|Sense-resistor upper Kelvin node →100ohm →CS;100pF C0G CS→PGND. No extra slope-compensation resistor fitted; calculated below.|
|6|COMP|10.0 kΩ in series with 100 nF to PGND, in parallel with 1.5 nF C0G directly from COMP to PGND. Use the quiet PGND connection at the IC/sense return, following TI's layout; AGND joins at the defined common star.|
|7|AGND|QuietPACK_NEG analogue star; joinPGND/EP underIC perTI layout.|
|8|FB|180k0.1% fromORIN_RAW_19V toFB;10k0.1% FB→AGND; nominal19.000V.|
|9|SS|1uF25V X7R toAGND; ramp from battery-level precharge to19V approximately23–42ms nominal over14.6–11V.|
|10|RT|87.6k1% toAGND; approximately249.6kHz.|
|11|PGOOD|Explicit NC; no new inter-board signal.|
|12|UVLO/EN/SYNC|56.2k1% fromBOOST_IN;10k1% toAGND.100nF toAGND for noise filtering. Not tied to software/e-stop. Nominal rising9.93V, falling≈9.32V with5uA hysteresis; corner rising<11V. This is converterUVLO, not a qualified pack low-battery cutoff.|
|13|Exposed pad|AGND/commonPACK_NEG and thermal plane.|

### Exact power components and footprint decisions

| Functional identity | Selected MPN/value | Electrical mapping / placement footprint |
|---|---|---|
|ORIN_L|Bourns **SRP1770TA-6R8M**,6.8uH20%,19A referenceRMS,32Atyp20%-dropIsat,9.2mohmmaxDCR|`Device:L`, `Inductor_SMD:L_Bourns_SRP1770TA_16.9x16.9mm`. Pad1BOOST_IN,pad2ORIN_SW. Stock footprint readback: two3.15×12.5mm pads atx±7.675mm.|
|ORIN_Q|TI **CSD18540Q5B**,60VN-MOS,3.3mohmmax at4.5V gate|`Transistor_FET:CSD18540Q5B`, stock `Package_TO_SOT_SMD:TDSON-8-1`. Pads1/2/3source→ORIN_SENSE_HI;4gate;5drain→ORIN_SW. Library land mergesphysical drain5–8/thermal into pad5, consistent with grouped symbol. Exact maker land comparison is still writer/reviewer responsibility; do not add a fictitious groundEP.|
|ORIN_D|ST **STPS20L60CT**,dual60V2×10ASchottky|Custom or `Device:D_Schottky_Dual_AAK` only after verifying pinmap; `Package_TO_SOT_THT:TO-220-3_Vertical`. Physical1A1 and3A2 tiedORIN_SW;2commonK/tab→ORIN_RAW_19V. Do not ground the heatsink/tab. A1/K/A2 pin arrangement must override any genericAAK number assumption.|
|ORIN_RS|Vishay **WSL2512R0080FEA**,8mohm1%1W|`Device:R`, `Resistor_SMD:R_2512_6332Metric`. UpperterminalORIN_SENSE_HI,lowerPACK_NEG;100ohmCSfilterKelvin tapsupper. Add separateKelvinrouting despite2-terminalpart.|
|Boost input bulk|1×Panasonic **EEUFR1V102**,1000uF35V,12.5mmdiameter20mmhighP5|`Device:C_Polarized`, `Capacitor_THT:CP_Radial_D12.5mm_P5.00mm`;plusBOOST_IN,minusPACK_NEG. Inputcap supplies ripple; charge from battery also needs inrush assessment.|
|Boost local input|2×existing **GRM32ER71H106KA12L**,10uF50V1210 +100nF **C0805C104K5RACTU**|BOOST_IN→PGND nearL/Qloop. Reuseexisting exactparts ifrefsavailable.|
|Raw output bulk|2×Panasonic **EEUFR1V102**,1000uF35V each, same radialland|ORIN_RAW_19V→PGND,2mFnominal1.6mFmin. Maker2.6Arms100kHz percap;18mohmmaximpedance; parallelbank5.2A reference ripple capability. Largeprototypebank chosen to avoid undocumented small-cap ripple ratings; not a compact optimized finalBOM.|
|Raw output local|2× **GRM32ER71H106KA12L**,10uF50V1210 +100nF **C0805C104K5RACTU**|ORIN_RAW_19V→PGND beside ORIN_D; bulk and ceramic loops short.|
|Post-eFuse local|1× **GRM32ER71H106KA12L**,10uF50V1210 +100nF **C0805C104K5RACTU**|ExistingORIN_CONV_OUT_POS→PACK_NEG; do not move large2mFbankaftereFuse without recalculatingramp.|
|Bleeder|10k **CRCW120610K0FKEA**,1206|ORIN_RAW_19V→PACK_NEG,≈36mW at19V. Not an emergency discharge guarantee.|
|Optional snubber pads|10ohm **CRCW120610R0FKEA** series1nF100V C0G **C1206C102J1GACTU**, bothDNP|Seriesbranch ORIN_SW→R→C→PGND. Tune only from a bounded switching/ringing evaluation; DNP is deliberate.|

Primary sources: [Bourns SRP1770TA](https://www.bourns.com/docs/Product-Datasheets/SRP1770TA.pdf), [TI CSD18540Q5B](https://www.ti.com/lit/ds/symlink/csd18540q5b.pdf), [ST STPS20L60C](https://www.st.com/resource/en/datasheet/stps20l60c.pdf), [Panasonic EEUFR1V102](https://industrial.panasonic.com/ww/products/pt/aluminum-cap-lead/models/EEUFR1V102), [Vishay WSL](https://www.vishay.com/docs/30100/wsl.pdf). Do not infer supplier stock from design selection.

### Boost small-part MPNs

Unless otherwise stated allresistors0805 `Resistor_SMD:R_0805_2012Metric`, allnonpolarcap0805. Values/connections as pin table above:

-180k0.1% **RT0805BRD07180KL** /10k0.1% **RT0805BRD0710KL** feedback.
-87.6k **CRCW080587K6FKEA** RT;56.2k **CRCW080556K2FKEA** UVLOupper;10k **CRCW080510K0FKEA** UVLOlower andCOMPseries;100ohm **CRCW0805100RFKEA** CSfilter;4.7ohm **CRCW08054R70FKEA** gate;100k **CRCW0805100KFKEA** gatepulldown;10ohm **CRCW080510R0FKEA** BIASfilter.
-100nF50V **C0805C104K5RACTU** forCOMPseries/BIAS/VCC/UVLObypass as assigned;1uF25V **C0805C105K3RACTU** forSS/VCC/BIAS;100pF50VC0G **C0805C101J5GACTU** CSfilter;1.5nF50VC0G **C0805C152J5GACTU** HFcomp.

### Output fault isolation — TPS26630RGER, not26632fixedclamp

Use stock `Power_Management:TPS26630RGE`, exactMPN **TPS26630RGER**; `Package_DFN_QFN:Texas_RGE0024H_VQFN-24-1EP_4x4mm_P0.5mm_EP2.7x2.7mm_ThermalVias`. Native Konnect readback verifiedsymbolpins1–25 andstockland. The eFuse is **after boost**: its6A siliconclass must not carry the7.6–8A low-batteryinput. TPS26630 avoidsTPS26631's2×pulse-overload allowance and provides adjustableOVcutoff unlike26632's35Vclamp. [Primary datasheet RevG](https://www.ti.com/lit/ds/symlink/tps2663.pdf), Table5-1,6.5,8.4.

| Pad | Function | Exact connection |
|---:|---|---|
|1,2|IN|ORIN_RAW_19V.|
|3|B_GATE|NC; no externalblockingMOSFET in thisprototype.|
|4|DRV|NC.|
|5|IN_SYS|ORIN_RAW_19V, shorttoIN as required whenBFETomitted.|
|6|UVLO|140k0.1% upper fromRAW;10k0.1% lower toGND; nominal18V rising,16.83V falling. Blocks initial10–14.6V diodepass-through precharge reachingcarrier beforeboostready.|
|7|OVP|150k0.1% +2.49kohm0.1% inseries upper fromRAW;10k0.1% lower toGND. Nominal19.4988Vcutoff. See tolerancehold below.|
|8|GND|PACK_NEG, explicit groundconnection inaddition toEP.|
|9|dVdT|100nF50V X7R toGND; controlledpost-eFuseoutputramp.|
|10|ILIM|4.70k0.1% **RT0805BRD074K7L** toGND; nominal3.83A.|
|11|MODE|ExplicitNC/open = latch-off for overload/thermal. Do notground(auto-retry).|
|12|SHDN|ExplicitNC/open, internalpullup enablesnormallyON. ThispinmustnotconnecttoOrinRaw19V: no directbattery/gatebiasassumption. Resetfaultonlyby supervised mainpowercycle; no new MCUresetpath.|
|13|IMON|NC; existingINA226remains currenttelemetry.|
|14|FLT|Localtestpoint only, optional100kpulluptoLOGIC3V3onlyifthatrailalreadyavailablewithoutnewinterface; defaultNC. Do nottie toPGOODorboostEN.|
|15|PGTH|Outputdivider140k0.1% frompost-eFuseORIN_CONV_OUT_POS;10k0.1% toGND, nominal18Vgood threshold. Needed evenifPGOODunusedbecausePGTHalso influences recoveryrampbehavior.|
|16|PGOOD|ExplicitNC; no inventedconsumer.|
|17,18|OUT|ORIN_CONV_OUT_POS, existingRSH3upstreamnode.|
|19–24|NC|ExplicitNC, no copperconnection.|
|25|Exposedgroundpad|PACK_NEG/thermalplane withqualifiedviaprocess.|

Dividers use Yageo RT0805 thin film, 0.1%, 25 ppm/°C, 125 mW:140k **RT0805BRD07140KL**,150k **RT0805BRD07150KL**,2.49kohm **RT0805BRD072K49L**,10k **RT0805BRD0710KL**. Allthree dividerlowerlegs are distinct resistors; do not merge their nodes. eFuseinput100nF50V **C0805C104K5RACTU** directlyIN/GND;dVdTusesanother identicalpart.

**Deliberate prototype limits:** KILIM≈18A·kohm,4.7kohm gives3.8298A nominal; ±7% plus0.1% resistor yields approximately3.56–4.10A. At protectedoutput≈18.8V the lower-currentcorner is≈67W; retain63Wallocation, no guaranteed75Wdelivered. Ifactualcarrier permits>4.2A,ILIMcouldlaterbereviewed; noautomaticincrease.

OVPref1.176–1.224V,0.1%dividererrors and±150nAleakage produce approximately**19.05–19.95V staticcutoff at 25 °C (see the expanded temperature bound below)**. This 25 °C static calculation is below 20 V, butlowerboundoverlaps19Vconverter'sworststatic/rippleextreme; possible nuisancecutoffisexplicitHOLD. Cutoffdelaycanbe14us atspecifiedoverdrive,so**thisisnotaguaranteed20Vdynamicceiling**. Unknowncarrierlimit, booststartup/FBfaultovershoot and energypassedbeforecutoff remainqualificationholds. Keeping19Vprovisionaltargetratherthanquietlyretuning18.5V isintentional. OVPnormallyrecoverswithitsownhysteresis;MODElatchdoesnotmakeeveryfaultlatched.

At3.83A,31mohmtypicalinternalFETdissipation≈0.455W; at4.10A/50mohmconservativehotassumption≈0.84W. Thisrequiresgroundcopper/thermalvias. With100nFdVdT,nominalramp500V/s,19Vrise≈38ms. Use0.8×timeonlywhenquoting10–90%rise. Existinglocal10uFplusanadditional**1mF maximum unverifiedcarrierinputcap screen** implieschargingcurrent≈0.5A andeFusechargingenergy≈0.18J; thisisanalyticalscreen,notactualcapidentity. Activecarrierstartupconsumptioncanforcecurrentlimit/thermalregulation; SOA/unknowncapacitive-loadstartup remainsaqualificationHOLD, notareason to leave pinsundefined.

ThisnoBFETvariantdisconnectsforwardshort-circuitcurrentbutdoes**not**claimreversecurrentblockingifcarrierisexternallypowered. Do notconnecta secondcarrierpowersupply; absentactualbackfeedapproval, keepaHOLDoraddTI'sexternalBFETcircuitunderaseparatelyreviewedextension. Do nottreattheboostdiodeasaneFuse reverse-blockingfunction.

### Arithmetic and compensation screen

At 75 W, 11 V and 90% efficiency, average input current is 7.58 A (8.02 A at 85%). For 19 V plus an assumed 0.5 V diode drop, D ≈ 1−11/19.5 = 0.436. With 6.8 µH / 249.6 kHz, ripple is 2.83 A peak-to-peak, or 3.53 A at −20% inductance; peak current is approximately 9.79 A at the 85% efficiency screen. The 8 mΩ sense resistor sets a 12.5 A nominal threshold. The 100 Ω CS filter resistor also carries the IC's programmable slope-source current and can add approximately 3 mV of ramp; it is not electrically zero additional slope compensation. Allowing that 3 mV and the 93 mV minimum threshold gives approximately (93−3) mV / 8.08 mΩ = 11.14 A minimum current threshold before remaining dynamic/frequency tolerances. This remains above the 9.79 A calculated operating peak. The inductor's 32 A typical saturation reference exceeds that paper limit; hot inductance and temperature remain unverified. The internal 40 mV slope criterion R_S < 1.66 × 40 mV × Lmin × f / (Vout+Vf−Vinmin) gives approximately 10.6 mΩ; 8 mΩ meets it. No separate RSL is fitted. The 100 Ω / 100 pF filter time constant is 10 ns. Duty remains below 0.5 over the 11–14.6 V planning range.

RT=(2.21e10/f)−955;87.6kgives249.56kHz. Feedback1Vreference×(1+180k/10k)=19V;1%reference+0.1%divider givesapproximately18.774–19.226Vstaticrange, beforeload/line/temperatureanddynamicterms.

Compensationderivedfrom[TI SNVA824](https://www.ti.com/lit/pdf/SNVA824), equations23–28,simplifiedCCMmodel:2mFnomCout,8mohmRs,Vout19V, Vin11V,gm2mA/V,Gcomp0.142,10kRcomp →crossover≈861Hz (≈1.14kHzat14.6V).Rload19²/75=4.813ohm;plantpole≈33Hz;100nFseriesCcompplaceszero159Hz(closegeometricmean169Hz);1.5nFHFCplacespole≈10.6kHz. Parallel18mohmcapbank→9mohmreferenceESRzero≈8.84kHz;usecomplexbankmodelwhencheckingloop.RHPzeroatL6.8uH,D'=11/19.5≈35.8kHz;floopwellbelowonefifth~7.2kHz. Theseareanalyticalstartingvalues,notmeasuredphasemargin. Componenttolerances/MLCCbank/ESRfrequencydependencerequireindependentreviewbutallcompensationpartsarepopulatedfunctionalvalues.

OutputcapacitorRMSapproxIout×sqrt(D/(1−D))≈3.47Aat75W;twoFRcapsrefcapacity5.2Aprovidesroomtemperaturepaperheadroom.InductorRMS≈8.09Aat85%screen;9.2mohmmax20CDCRloss≈0.60W,hotresistancehigher.Switchroomtemperatureconductionusing3.3mohm≈0.10W;allowhigherhotresistanceplusgatedrive/switchingloss.DualdiodeconductionusingSTmodelandparallelcurrent≈1.7–2W;verifyTO220coolingandhotsurfaceclearance.GatedriveestimateQg41nC×6.85V×250kHz≈70mW;controllerlinearregulatorlossadditional.Lossbudgetat90%overallis8.33W; at94%4.79W, neitherclaimedachieved.

### Startup precharge and placement holds — visible rather than hidden

Boostinput→inductor→rectifier→RAWbankconductsevenwhencontrolleroff. **DownstreamTPS26630doesnotlimitchargingofRAWcaps.**2mFrawbankstores0.213Jat14.6Vbeforeboosting,plusinput1000uFcharge0.107J.F6fuse15Asourceplaceholderdoesnotalonequalifypeakinrush.RLCringing, mainrelaycontactstress, sourceBMSresponseandF6I²tremainexplicitqualificationHOLD. Cold/hotseriesNTCsarenotinsertedasanunreviewedfix.Increasingrawbankorcallingsoftstartaninputinrushlimitwouldbeincorrect. Ifanalysisofactualsourceimpedancefails,aninputexternal-MOSFET10Ahot-swap/prechargeblockmustbeadded; currentrecipeiscompletefunctionalprototypewiththatstartup-ratingholdandisnotreleasedforenergizing.

Placement: keepBOOST_INcapacitor/L/Q/RS/diode/rawceramichigh-currentloopshort, broadreturns; senseCSfromresistorbodyKelvin;COMP/FB/RT/SSquietandawayfromSW; diode-tablargecathodecopper orisolatedheatsink withclearance; eFuseafterrawbanknearRSH3,fullthermalpadground; dividersquietandKelvin.Rawbanktwo12.5mmcansand16.9mminductorrequiresrealestate—reserveabout45×40mmforpowerpartsplusthermal/connectorclearancependingboardfit,notanexactplacementapproval.

### Stage2 translation acceptance

Writer maytranslateallconnections/valuesnowwithHOLDnotesshortandseparatefromwiring; no power-upisapproved. CheckLM51551custom12+EPmap, CSDgroupeddrainmap, dualSchottky1/3A2K, eFuse24+EPmap; removeoldi1Ctrim/enable/unusedpadswithoutchangingrootports. ExportfreshBOM/netlist/ERC; traceF6→L→D→eFuse→RSH3andallregulatorfeedbacknodes; renderSheet08andallaffectedroot/Sheet06pages. Reviewerchecksstaticnetfunctionsseparatelyfromplacement/thermal/hardwareclaims. If anunknownnativepin/footprintpreventscorrecttranslation,stopthatpartandreturnevidence—do not inventa compatiblepackage.
