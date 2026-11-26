# PCB-A current component budget — 2026-10-31

Working budget: approximately INR12,000 before GST for parts consumed by one PCB-A. Use INR11,000–14,000 as a conservative planning range (approximately INR12,980–16,520 if an illustrative18%GST applies). This is not a fully quoted procurement BOM or a delivered cart total.

Basis: fresh canonical schematic export `current-bom.csv`,223 rows including4DNP and20 bare copper test pads.199 remaining rows describe purchased components or assembly boundaries; MOD1 is expanded into its two PCB-side Phoenix headers for this board-only estimate. The retained external converter itself is separate. Removed TDK/LM51551 Orin conversion parts are not charged; current TPS259824LNRGER direct-feed protection is included. New parts with blank MPN fields are budgeted from their selected Values/proposed replacements, not priced as zero.

## Group budget, before GST/freight

| Group | INR | Evidence type |
|---|---:|---|
| Relays, board connectors including F1 interface,4shunts,8branch fuses and8holders |4,500–5,300| Detailed catalogue/allowance worksheet power-connectors.md; centre4,732.12 |
| Two additional PCB-side1720796 headers represented by MOD1 |600–900| Explicit allowance; avoid omitting these or charging the module itself as a PCB component |
|14 U-reference ICs plus MOD3 controller |2,000–2,300| Dominant exact catalogue anchors below; smaller IC allowances |
| L4/L5 inductors |500–650| Exact older/current catalogue anchors159.55+413.81=573.36; stock/checkout not guaranteed |
|52 capacitors, including proposedC85 |1,200–1,800| Four10uF50V Murata at78.74 and four22uF25V at carried72.68 anchors; remaining precise capacitors/electrolytics allowance |
|80 non-shunt resistors |1,200–1,800| Includes7existing premiumTNPU selections, new182ohm/UVLO/IMON values and ordinary/high-power resistors. Not all exact resistance values separately quoted |
|13 transistors plus12 diodes/LEDs |300–600| Engineering allowance, including newD15/D16 and proposedD6/D9 |
| Group sum |10,300–13,350| Rounded conservatively to11,000–14,000 planning range |

Do not report the range midpoint as an exact quoted BOM. The amount can change when PCB Power supplies an actual assembly/procurement quote and exact stock/MOQs/alternatives are settled.

## Retrieved semiconductor price anchors

| Part | Quantity | INR each | Extended | Source |
|---|---:|---:|---:|---|
|INA226AIDGSR|4|95.00|380.00|https://evelta.com/ina226aidgsr-current-monitor-regulator-high-low-side-10ma-10-vssop/ (exGST explicit; stock template mixed) |
|LM2596SX-5.0/NOPB|1|141.74|141.74|Evelta indexed catalogue https://evelta.com/categories?page=176&sort=alphadesc ; exact product page unavailable; price anchor only |
|AP2112K-3.3TRG1|1|24.23|24.23|https://www.mouser.in/en/ProductDetail/Diodes-Incorporated/AP2112K-3.3TRG1?qs=sGAEpiMZZMvYvv22R2xfeH5Si6WlLh7GjyYKqts64HE%3D |
|TPS2553DBVR-1|2|106.05|212.10|https://www.mouser.in/en/ProductDetail/Texas-Instruments/TPS2553DBVR-1?qs=sGAEpiMZZMvjbjwkTuU2aeCtJxxZrbO%252B0JEtFD9HSFs%3D |
|TPS259480LYWPR|1|186.78|186.78|https://www.digikey.in/en/products/detail/texas-instruments/TPS259480LYWPR/22106851 ; retrieved page has10month crawl age, not fresh checkout |
|TLV1702AIDGKR|1|189.73|189.73|https://in.element14.com/texas-instruments/tlv1702aidgkr/comparator-dual-780ns-vssop-8/dp/3118546 |
|TPS259824LNRGER|1|409.91|409.91|https://www.digikey.in/en/products/detail/texas-instruments/TPS259824LNRGER/10273230 |
|TPS56837RPAR|1|319.14|319.14|https://www.digikey.in/en/products/detail/texas-instruments/TPS56837RPAR/22107181 |
|Exact anchor subtotal|12physicalICs|—|1,863.63|ExcludesU11/U12/U13, included in the remaining allowance |

The anchor rows cover12physicalICs. Three remaining ICsU11/U12/U13 bring the total to15 (14U-reference parts plusMOD3). U11's LionCircuits listing is72.65; U12/U13 use the remaining allowance. Do not infer all quantity1 parts are in stock from their displayed price.

Other passive price anchors: four GRM32ER71H106KA12L at78.74 each from https://in.element14.com/murata/grm32er71h106ka12l/cap-mlc-10uf-x7r-50v-1210/dp/4540397 ; C1206C106K3RACTU three at110.42 on https://www.lioncircuits.com/parts/C1206C106K3RACTU ; TNPU080510K0BZEA00 one-piece153.82 indexed Mouser India anchor. The7TNPU devices are still in the current schematic despite cheaper precision choices in the new converter blocks. A further accuracy/tolerance-reviewed cost pass may reduce this group; no new replacements are applied here.

## Separate costs and first-purchase effects

- PCB fabrication, assembly/stencil, freight/import handling, cable mates/contacts/wires/labour, external main-fuse assembly, enclosure, display/PCB-C electronics and the other robot boards are excluded.
- The selected panel E-stop has an indicative old indexed Indian price4,247inclGST; exact models/prices for the other three physical controls remainTBD. See panel-arm.md. Do not fold the mushroom into PCB-A and also charge it again on PCB-C.
- MOD1 REES52 XL4016E1 is retained: no additional module purchase if reused. A209rupee REES52 reference listing is a family comparison, not proof of an exact replacement PCB revision. Mechanical support, mates and module current/cooling verification remain separate.
- F2–F9 need8elements AND8holders. Buying10holders at81.38 costs813.80, less than8at106.10=848.80, leaving2spares. This changes the cost allocated to a consumed board versus the initial cash spend.
- The scoped connector/fuse/relay/shunt initial basket is approximately5,944beforeGST rather than4,732consumed, due to MOQs/spares. Other MOQ/freight differences have not been fully priced. First-order cash will exceed the consumed BOM.
- Phoenix/IDC INR allowances use a declared budget90INR/USD conversion, not a verified spot rate. No overseas currency amount was presented as a firm INR checkout quote.

No active KiCad sources, component choices or purchases changed. This report consolidates panel-arm.md and power-connectors.md with current source/export inspection and bounded catalogue research; it does not establish ratings, fabrication or hardware readiness.
