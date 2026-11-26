# PCB-A part-metadata review —2026-10-31

Read-only review of the parent's freshly exported `schematic-bom.csv`. No schematic, board, library or memory changed. This report is the only file written by this reviewer.

Source CSV SHA256: `751A4A1C997F4179B89FE8AA801D1577D469CFB4A56ED4400D23DFE268723A36`.

## Result

223 reference rows.188 populated exact-MPN pairs agree between `MPN` and `Manufacturer Part Number`; all188 also name a manufacturer. No conflicting pair found.35 blank MPN rows classify as10 ordinary PCB component gaps,1 supported module/assembly boundary,20 copper test pads and4 explicit DNP reservations. Only the4 DNP rows have blank footprints; every intended populated reference has a footprint assigned. Assignment is not evidence of physical fit.

## Exact component metadata still to complete

| References | Current saved Value | Finding / next action |
|---|---|---|
| U14 | TPS259824LNRGER | Exact device chosen and correct custom footprint assigned, but both MPN fields and Manufacturer blank. Populate both identifiers and Texas Instruments; this does not require another device selection. |
| D15 | SMBJ15A-E3/52 | Exact choice in Value, both MPN fields/Manufacturer blank. Populate identifier and Vishay. |
| D16 | B540C-13-F | Exact choice in Value, both MPN fields/Manufacturer blank. Populate identifier and Diodes Incorporated. |
| C85 |4.7nF C0G50V,0805| Select an exact orderable C0G50V0805 capacitor and populate its fields; do not restore the old100nF X7R part. |
| R112 |182ohm1%,0805| Select exact orderable part and populate fields. |
| R113 |100kohm0.1%,0805| Select exact0.1% part and populate fields. |
| R114 |13kohm0.1%,0805| Select exact0.1% part and populate fields. |
| R115 |1kohm1%,0805| Both MPN fields blank, Manufacturer still Yageo. Select exact1% part, reconcile Manufacturer; do not treat retained Manufacturer as part identification. |
| D6,D9 |Green drive/arm indicator,LED0805| Two old drawing/selection holds, not introduced by Orin simplification. Select an exact0805 green LED and verify polarity/package land mapping. |

The8 new Orin gaps and2 older LED gaps are the procurement-field cleanup list. R113/R114 accuracy and C85 dielectric are functional requirements, not interchangeable generic metadata.

## Intentional exclusions and assembly accounting

- **TP1–TP20:** bare copper2mm test pads. No purchased test-point component/MPN required; do not invent one or count20 missing purchased parts.
- **J7,J11,K2,RPRE1:** explicitly DNP, footprintless reservations. They are intentionally unselected; preserve this distinction when filtering BOM and checking PCB parity.
- **MOD1:** retained REES52 XL4016E1 assembly boundary. Its4 logical nodes use two Phoenix headers in a custom adapter footprint, not the raw XL4016 IC or a qualified raw converter-module footprint. Existing selection docs retain that assembly; close the external assembly identity, two headers/mates and mechanical mounting in an assembly/harness list rather than inventing a single silicon MPN for this boundary.
- **F1:** saved MPN1720796 is the PCB Phoenix header used for the external positive-only fuse loop, intentionally different from a30A fuse element. Its different footprint name versus J2 with the same1720796 MPN is not a conflict. External fuse0498030.M, holder04980900ZXT and plug1777833 are recorded in closure/build-log documentation but are not represented as individual rows in this narrow CSV; ensure assembly purchasing expands these items. Never replace F1 metadata with a blade/MIDI fuse MPN while keeping the connector footprint.
- **F2–F9:** element MPN and holder footprint are different purchased objects by design. The separate holder field records `Keystone3557-2` for all8; expand8 holders plus8 elements when producing a purchase BOM. Use3557-2 as the normalized holder MPN and Keystone as its manufacturer in that expanded list.

## F6 checked

Current CSV consistently records `0287010.PXCN` in both MPN fields, Littelfuse, Value10A and Keystone3557-2 holder. Manufacturer287ATOF datasheet identifies0287010 as10A/32V and the.PXCN ordering suffix as tin-plated2000-piece factory packaging. This is a valid identifier, not an accidental retained15A fuse. A distributor may split factory packages; do not interpret the suffix as requiring Kartik to buy2000. Final current/temperature/time-current coordination remains provisional.

Primary source: [Littelfuse287ATOF datasheet, ordering table and ratings](https://www.littelfuse.com/assetdocs/littelfuse_datasheet_287_atof_r2.7.pdf?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40). Exact commercial suffix is also listed by DigiKey asF4199-ND; no current Indian stock/price qualification claimed here.

## What this review does not establish

Existing custom/held physical mappings such as J4 XT30 polarity, K1 round-hole substitute, relay body/duty, MOD1 mechanical identity and new IDC harnesses remain physical/assembly gates even with populated MPNs. Older closure headings contain superseded TDK/19V converter descriptions; the fresh CSV implements U14 TPS259824LNRGER direct-feed choice and F6=10A.

Repeated100nF capacitor descriptions specifying10/16V while the selected MPN is50V, and10uF descriptions specifying10V while the selected MPN is25V, are lower-voltage descriptive leftovers rather than evidence of an electrically underrated selected component. Normalize descriptions in cleanup without changing approved values or choosing lower-rated replacements automatically.

This was a field-completeness/consistency audit with existing design-source classification and focusedF6 manufacturer verification, not a fresh exhaustive manufacturer-datasheet, footprint, stock or thermal review of all188 populated identifiers. Proceed to the parent's physical footprint audit, resolve exact blocking assets, synchronize the schematic/PCB with preservation checks, then resume placement.

## Proposed ready-to-enter completion table — not applied

Enter the same identifier in both MPN fields. These are source-selection proposals for the existing values/packages; no part was placed or replaced by this reviewer.

| References | Proposed MPN | Manufacturer | Required nominal specification / reason |
|---|---|---|---|
| U14 | TPS259824LNRGER | Texas Instruments | Retain selected device already named in Value;26contact RGE0024M custom footprint, not generic singleEPQFN24. |
| D15 | SMBJ15A-E3/52 | Vishay | Retain selected unidirectional15Vstandoff SMB TVS already in Value. |
| D16 | B540C-13-F | Diodes Incorporated | Retain selected5A40V SMC Schottky already in Value. |
| C85 | C0805C472J5GACTU | KEMET |4.7nF5%C0G50V0805; exact manufacturer part sheet verified. |
| R112 | CRCW0805182RFKEA | Vishay |182ohm1%0805 thickfilm, same ordinary resistor family already used elsewhere. |
| R113 | RT0805BRD07100KL | Yageo |100kohm0.1%25ppm/C0805 thinfilm. |
| R114 | RT0805BRD0713KL | Yageo |13kohm0.1%25ppm/C0805 thinfilm. |
| R115 | CRCW08051K00FKEA | Vishay |1kohm1%0805; reuse existing R11/R58 part. Update the retained Yageo manufacturer text accordingly. |
| D6,D9 | LTST-C170KGKT | Lite-On |Green0805 indicator. No other selected greenLED exists in current BOM to reuse, so this is a new proposed selection. |

Primary evidence:

- [KEMET/Yageo exact C85 specification](https://yageogroup.com/download/specsheet/C0805C472J5GACTU):4.7nF5%C0G50V0805, nominal2x1.25x1mm. [TME India catalogue](https://www.tme.com/in/en/details/c0805c472j5gactu/mlcc-smd-capacitors/kemet/) lists this exact suffix.
- [Yageo R113 exact specification](https://www.yageogroup.com/component-documentation/download/specsheet/RT0805BRD07100KL) and [RT series ordering/dimension specification](https://yageogroup.com/content/datasheet/asset/file/pyu-rt_1-to-0-01_rohs_l): B=0.1%,D=25ppm/C,0805 and resistance code. R114 exact suffix confirmed in [LionCircuits India catalogue](https://www.lioncircuits.com/parts/RT0805BRD0713KL); its exact generated maker specsheet was unavailable through the browser, so technical code interpretation is grounded in the maker series datasheet.
- [Vishay CRCW family specification](https://www.vishay.com/docs/20035/dcrcwe3.pdf); [exact182ohm catalogue entry](https://www.digikey.com/en/products/detail/vishay-dale/CRCW0805182RFKEA/1175551). R115's identical part is already selected in the current BOM.
- [Lite-On manufacturer LED datasheet](https://optoelectronics.liteon.com/upload/download/DS22-2000-073/LTST-C170KGKT.pdf), indexed primary content verified: green0805 and electrical limits. [LionCircuits India catalogue](https://www.lioncircuits.com/parts/LTST-C170KGKT). R10=3.3kohm and R16=1.5kohm are unchanged; even a conservative(14.6V-1.9V)/1.5kohm calculation is8.47mA, below20mA. This nominal screen does not replace hot-current/visibility qualification.

For the new LED, verify manufacturer cathode identification against symbolK and footprintpad1 and compare recommended lands before accepting it for PCB placement. Existing0805 package assignment alone is not that verification. The proposed passive MPNs preserve generic footprint sizes; per-part land/bias/process qualification remains part of the following audit.

Supplier links demonstrate catalogue identity/India-facing sourcing leads, not delivered quotes, current checkout stock, genuine-parts authorization or purchasing approval. No runtime or hardware activity performed.
