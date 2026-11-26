# PCB-A component-cost reconciliation — 3 November 2026

Working estimate: approximately **INR10,400 before GST**, using the current saved schematic selections, dated catalogue anchors and explicit allowances. This is a reconciliation of the earlier INR10–13k planning range, not a completely quoted BOM, checkout basket or purchase authorization. Do not treat estimated subtotal precision as quote accuracy.

## Current design identity

Konnect `export_bom` generated `current-bom.csv` from the canonical root schematic. CSV SHA256: `3944B33FA58B0BA570514432EB9D01360C99D040EF987A25A59DED35CA3F6137`. Export includes221 rows, four DNP and20 bare-copper test pads; these24 rows have no fitted component cost. MOD1 represents two bought terminal blocks; eight branch fuse holders are additional to their eight fuse elements. There are approximately206 physical bought pieces consumed by one PCB-A.

This is the saved schematic BOM, not a statement that unsaved editor fields or PCB metadata are synchronized. No KiCad native file or component selection was changed in this analysis.

Fresh export confirms:

- F1 still has MPN1720796 and value30A MIDI: it is the Phoenix interface for an external main fuse. The proposed MAXI holder/fuse is NOT implemented in this exported schematic and is not priced as implemented here. External fuse/holder/mate/harness cost is outside the board-only figure.
- J2=691218410002. J3/J4/J6 and the two MOD1 terminals use691137710002 (five small blocks total).
- J8/J10 are now DS1013-20RSIB-B-0 and DS1013-40RSIB-B-0, respectively. The old vertical40-way header's price is not carried over; the new J10 allowance is INR70.20, based on the documented USD0.78 catalogue price and a declared90INR/USD budgeting factor, not a live exchange rate.
- U14=TPS259824LNRGER, direct battery protection for Orin; MOD3=TPS56837RPAR. No TDK/Orin boost converter or old TPSM63610 cost is included.
- Seven TNPU resistors R43–R49 remain; no proposed passive savings are credited.
- Capacitors are50 fitted pieces; C59/C60 are the two remaining22uF output capacitors. No retired C61/C62 cost.

## Twenty largest grouped cost lines

Ranked by extended cost on one board. Identical MPNs are grouped, and closely related families are explicitly combined (precision resistors, standard resistors, shunts, fuse elements). This is NOT a ranking of20 individual physical parts or a claim of20 fully closed supplier quotes. `A` means an engineering/conversion allowance; `C` is a carried catalogue anchor from31October–2November; `R` is a current-turn retrieved catalogue figure. Stock, taxes, MOQs and checkout remain separate.

|Rank|Component/family and references|Qty consumed|Unit basis INR|Extended INR|Evidence|
|---:|---|---:|---:|---:|---|
|1|Panasonic ACP331 actuator relays, K3/K5|2|551.44|1102.88|R|
|2|Vishay TNPU premium precision resistors, R43–R49; five resistance MPNs|7|Mixed allowance|1000.00|A; exact10k example153.82 each, other values not separately quoted|
|3|Keystone3557-2 branch fuse holders, F2–F9|8|106.10|848.80|R|
|4|Four Kelvin shunts, RSH1–RSH4: CSS4J-4026R-1L00F, two WSK25125L000FEA, WSK2512R0100FEA|4|204.06+2x212.10+192.99|821.25|C|
|5|Panasonic ACB36101 / CB1a-T-P-12V main relay, K1|1|582.86|582.86|C|
|6|Wurth744325330 USB buck inductor, L5|1|413.81|413.81|C|
|7|TI TPS259824LNRGER Orin eFuse, U14|1|409.91|409.91|R|
|8|Remaining ordinary/other non-shunt resistors, excluding R43–R49|73|Mixed allowance|400.00|A; quantity breaks matter; includes higher-power and remaining low-cost precision values|
|9|INA226AIDGSR monitors, U1/U2/U7/U8|4|95.00|380.00|C; schematic field matches earlier Evelta price evidence|
|10|Littelfuse0287 branch fuse elements, F2–F9, mixed ratings|8|Mixed documented prices|336.45|C; holders counted separately above|
|11|TI TPS56837RPAR USB converter IC, MOD3|1|319.14|319.14|R|
|12|Murata GRM32ER71H106KA12L10uF50V capacitors, C51/C57/C58/C83|4|78.74|314.96|R|
|13|Phoenix1720796 external-main-fuse interface, F1|1|306.90 allowance|306.90|A; old TME USD3.41 at budget90INR/USD, unavailable in old snapshot|
|14|KEMET C1206C106K3RACTU10uF25V capacitors, C21/C23/C31|3|82.77|248.31|R, retrieved in immediately preceding passive-cost check|
|15|KEMET C1206C475K3RACTU4.7uF25V capacitors, C11/C16/C17|3|79.31|237.93|R, retrieved in immediately preceding passive-cost check|
|16|TI TPS2553DBVR-1 protected5V output switches, U5/U6|2|106.05|212.10|C|
|17|TI TLV1702AIDGKR auxiliary-monitor comparator, U10|1|189.73|189.73|C|
|18|Wurth691137710002 terminals, J3/J4/J6 plus MOD1x2|5|37.46|187.30|C|
|19|TI TPS259480LYWPR USB eFuse, U9|1|186.78|186.78|C|
|20|Wurth691218410002 drive output terminal, J2|1|164.00|164.00|C|
| |**Twenty-line subtotal**|||**8663.11**|Mixed price/allowance estimate|

## Complete reconciliation without double counting

|Additional fitted items, excluded from all20 lines above|Cost INR|Basis|
|---|---:|---|
|Remaining40 capacitors:26x100nF allowance120.00; C59/C60x22uF at72.68=145.36; remaining12 capacitors allowance250.00|515.36|Mixed catalogue/engineering allowance; nominal and effective-capacitance/ripple requirements remain unchanged|
|U3 LM2596=141.74; U4 AP2112=24.23; U11 supervisor=72.65; U12 optocoupler allowance60; U13 buffer allowance25|323.62|Carried semiconductor anchors plus explicit allowances|
|L4 Bourns SRP1265A-330M|159.55|Carried catalogue anchor|
|J1=72.00; J8=35.10; J10=70.20; J9=129.10|306.40|Carried anchors/conversion allowances; right-angle J10 price basis updated|
|13 transistors plus12 diodes/onboard LEDs|450.00|Engineering allowance; not an individually priced subtotal|
|**Remaining fitted subtotal**|**1754.93**| |
|**Complete illustrative component total**|**10418.04**|Use approximately10400; not an exact quote|
|Illustrative18% GST|1875.25|Tax assumption, not a supplier invoice|
|**Illustrative total with18% GST**|**12293.29**|Excludes all items below|

An alternative purchase of10 fuseholders at81.38 costs813.80 cash and leaves two spares; consumed allocation for eight holders becomes651.04. This reduces allocated fitted cost by197.76, while initial cash saving versus buying eight is only35.00. Do not apply both savings to the same total. Fuse rating MOQs can similarly increase first-order cash beyond consumed cost.

The earlier10–13k range used1050–1650 for50 capacitors and1200–1800 for80 non-shunt resistors. This worksheet makes these allowances explicit: capacitors1316.56 and resistors1400.00. No unimplemented part substitution savings are counted. The range remains a planning envelope; full price closure could move this centre in either direction.

## What is outside the number

Bare200x200 four-layer PCB fabrication, assembly/stencil, GST unless explicitly added above, freight/import handling, surplus MOQ inventory, mating plugs/ribbon/crimp contacts and wiring, external F1 fuse/holder/mate/harness, off-board REES52 converter (existing one can be reused), PCB-B/STM, PCB-C/display/physical switches, Orin computer/carrier, Cytron driver, arm, battery, enclosure and mounting hardware. Copper test pads and DNP parts are not purchased bodies. The off-board REES52 module is not MOD1's two terminal blocks and is not double-counted.

## Sources and checks

Current BOM export and readback succeeded. Normal git status refused repository ownership; command-scoped `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all` succeeded, with4582 existing changed/untracked entries observed before export. No global git config was modified. Native changes, ERC/DRC, thermal qualification, hardware tests, purchases and checkout quotes were not part of this cost-only task.

Important source discrepancy resolved: the ACP331 search snippet displayed337.55, but opening/finding the actual product page returned551.44 at1+,5+482.51,10+399.79.551.44 is retained. Alternative packaging, unrelated suffixes and bulk tiers not reached by a one-board quantity are not silently substituted.

Refreshed catalogue evidence:

- [ACP331, element14 India2503620](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620):551.44 at1+.
- [Keystone3557-2, element14 India2292904](https://in.element14.com/keystone/3557-2/fuse-holder-0-8x2-8mm-pcb-mount/dp/2292904):106.10 at1+,81.38 at10+.
- [TPS259824LNRGER, DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS259824LNRGER/10273230):409.91 at1+.
- [TPS56837RPAR, DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS56837RPAR/22107181):319.14 at1+.
- [Murata10uF50V, element14 India4540397](https://in.element14.com/murata/grm32er71h106ka12l/cap-mlc-10uf-x7r-50v-1210/dp/4540397):78.74 at1+.
- [KEMET10uF, element14 India2118134](https://in.element14.com/kemet/c1206c106k3ractu/cap-10-f-25v-10-x7r-1206/dp/2118134):82.77 at1+.
- [KEMET4.7uF, DigiKey India](https://www.digikey.in/en/products/detail/kemet/C1206C475K3RACTU/3471927):79.31 at1+.
- [TNPU10k Mouser India category](https://www.mouser.in/en/c/passive-components/resistors/film-resistors/thin-film-resistors-smd/?case+code+-+in=0805&pg=4&product+type=Thin+Film+Resistors&resistance=10+kOhms):153.82 example only; not a quote for every R43–R49 value.

Carried exact links and limitations:

- [31October hardware worksheet](../_bom_cost_20261031/power-connectors.md).
- [31October semiconductor/inductor/passive anchors](../_bom_cost_20261031/current-estimate.md).
- [2November cost review](../_bom_cost_20261102/estimate.md).
- [Right-angle J8/J10 selection and prices](../_connector_right_angle_20261102/selection.md).
- [Fixed-terminal supplier selection](../_terminal_simplification_20261101/selection-review.md).

Candidate cost reductions, not applied: replace unjustified TNPU selections after threshold/drift review; check equivalent lower-cost capacitors in existing packages; optimize fuseholder order quantities. No safety current/ripple/ESR or protection requirement should be lowered merely to meet a price target.
