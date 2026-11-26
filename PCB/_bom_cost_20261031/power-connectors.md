# PCB-A power hardware and connectors cost —2026-10-31

Scope: current223-row schematic BOM at `../_placement_readiness_20261031/schematic-bom.csv`; price ONLY F1's board header, J1/J2/J3/J4/J6/J8/J9/J10, K1/K3/K5, RSH1-RSH4,8branch fuse elements and8Keystone3557-2 holders. No native design changes or purchases. No Orin boost/TDK/TPSM63610 cost included. Root prices semiconductors/passives/inductors; a separate owner handles MOD1 and panel/harness allowances.

**Working consumed subtotal: INR4,732.12 before GST/freight. Use INR4,500–5,300 as the planning range for this scope.** This mixes catalogue quotes and explicitly marked allowances, not a fully stock-closed supplier basket. At the10-holder price break the allocated consumed subtotal becomes4,534.36, leaving2spare holders. Do not add both alternatives.

Prices retrieved2026-10-31, with source crawler snapshots ranging from days to months old; the differing dates are not simultaneous supplier commitments. Prices generally treated as net of GST; verify checkout. USD listings use a clearly stated **budget conversion90INR/USD**, not a claimed live exchange rate.18% illustrative GST would make4,732.12 become5,583.90, excluding all freight/import/assembly costs.

## Fifteen scoped cost lines

| References / item | Qty consumed | Unit INR | Subtotal INR | Evidence and buying constraint |
|---|---:|---:|---:|---|
| J1 AMASS XT60PW-M |1|72.00|72.00|[UAVGarage](https://uavgarage.com/shop/amass-xt60pw-male-connector/) lists72exGST,in stock; verify exact PW suffix/physical mapping. |
| F1,J2 Phoenix1720796 board headers |2|306.90|613.80|[TME India](https://www.tme.com/in/en/details/pc5_2-gf-7.62/pluggable-terminal-blocks/phoenix-contact/1720796/) listsUSD3.41qty1 but0stock. Conversion allowance, not currently purchasable quote. |
| J3 Molex43650-0215 |1|73.65|73.65|[element14 India1462894](https://in.element14.com/molex/43650-0215/conn-pcb-hdr-2pos-1row-3mm-tht/dp/1462894):1+73.65,min1,stock listed. |
| J4 AMASS XT30PW-M |1|35.00|35.00|**Family allowance** from[Evelta](https://evelta.com/amass-xt30pw-f-xt30pw-m-connector-plug-male-female/)35exGST/41.30incGST. Default page SKU is femaleF20.G.Y; male option exists but exact selected male suffix price is NOT independently closed. Allow35–75for this line. |
| J6 Molex39-28-1023 |1|38.03|38.03|[element14 India9732080](https://in.element14.com/molex/39-28-1023/conn-pcb-hdr-2pos-2row-4-2mm-tht/dp/9732080):10+38.03. Budget at minimum shown tier; initial10pieces380.30 if this channel is used. A qty1 source may reduce first-order cash despite higher unit price. |
| J8 CONNFLY DS1013-20SSIB1-B-0 |1|35.10|35.10|[TME India](https://www.tme.com/in/en/details/zl231-20pg/idc-connectors/connfly/ds1013-20ssib1-b-0/):USD0.39from2pieces,MOQ2.90INR/USDbudget conversion. |
| J9 Molex39-30-1080 |1|129.10|129.10|[element14 India9963391](https://in.element14.com/molex/39301080/conn-r-a-pcb-hdr-8pos-2row-4-2mm/dp/9963391):1+129.10,min1,stock listed. |
| J10 CONNFLY DS1013-40SSIB1-B-0 |1|43.20|43.20|[TME India](https://www.tme.com/in/en/details/zl231-40pg/idc-connectors/connfly/ds1013-40ssib1-b-0/):USD0.48from2pieces,MOQ2,4289stock in retrieved page.90INR/USDbudget conversion. |
| K1 PanasonicACB36101/CB1a-T-P-12V |1|582.86|582.86|[DigiKey India](https://www.digikey.in/en/products/detail/panasonic-industry/CB1A-T-P-12V/647036):qty1,145stock listed. |
| K3,K5 PanasonicACP331/CP1a-12V |2|551.44|1102.88|[element14 India2503620](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620):1+551.44,min1,122UKstock. **Current retrieved page is higher than older337.55snapshot.** This is not approval to substitute another relay. |
| RSH1 BournsCSS4J-4026R-1L00F |1|204.06|204.06|[Mouser India](https://www.mouser.in/en/ProductDetail/Bourns/CSS4J-4026R-1L00FE?qs=sGAEpiMZZMvdGkrng054t0lYSyekASSX3ZOMMMLi4b%2FHhqLZfDUdBA%3D%3D) lists exactF as alternative packaging,in stock,204.06. Main page FE price199.41 is NOT used as an unapproved MPN substitution. |
| RSH2,RSH4 VishayWSK25125L000FEA |2|212.10|424.20|[Mouser India](https://www.mouser.in/en/ProductDetail/Vishay-Dale/WSK25125L000FEA?qs=sGAEpiMZZMtlubZbdhIBIKSca06xG7Ld6lpNPrebAH8%3D):qty1,123stock,cut tape,min1. Another snapshot220.84; price tolerance remains. |
| RSH3 VishayWSK2512R0100FEA |1|192.99|192.99|[Mouser India](https://www.mouser.in/en/ProductDetail/Vishay-Dale/WSK2512R0100FEA?qs=sGAEpiMZZMtlubZbdhIBIJBkmPmPKs4esGyXKS6RfSQ%3D):qty1,9053stock. Lower[DigiKey135.68](https://www.digikey.in/en/products/detail/vishay-dale/WSK2512R0100FEA/12142494) has0stock in retrieved page, so not used. |
| F2-F9 Keystone3557-2 holders |8|106.10|848.80|[element14 India2292904](https://in.element14.com/keystone/3557-2/fuse-holder-0-8x2-8mm-pcb-mount/dp/2292904):1+106.10,10+81.38,min1.8holders at1+cost848.80; buying10costs813.80, which is cheaper cash and provides2spares. |
| F2-F9 Littelfuse0287 elements |8|mixed|336.45|Detailed mix below. Mostly MOQ5 by rating. F6 is now10A, not the old15A. |
| **Consumed subtotal** |||**4732.12**|No mates/cables/external fuse assembly/assembly labour included. |

Category subtotals: board connectors1039.88; relays1685.74;4shunts821.25; branch holders848.80; branch elements336.45. These32 physical purchased objects are not32 schematic references because holder/element pairs share an F-reference.

## Branch fuse element mix and MOQ cash

| Ref | MPN / rating | Consumed qty | Unit INR | Consumed INR | Source / status |
|---|---|---:|---:|---:|---|
| F2 |0287001.PXCN/1A|1|32.94|32.94|[element142137122](https://in.element14.com/littelfuse/0287001-pxcn/fuse-atof-1a-32vdc-fast-acting/dp/2137122),MOQ/multiple5. |
| F3 |0287015.PXCN/15A|1|35.42|35.42|[element142137129](https://in.element14.com/littelfuse/0287015-pxcn/automotive-fuse-15a-32v/dp/2137129),MOQ/multiple5. |
| F4,F5 |028707.5L/7.5A|2|64.97|129.94|[DigiKey India](https://www.digikey.in/en/products/detail/littelfuse-inc/028707-5L/3672105),qty1rate;5+53.508. |
| F6 |0287010.PXCN/10A|1|35.51|35.51|[element142137128](https://in.element14.com/littelfuse/0287010-pxcn/fuse-atof-blade-10a/dp/2137128),MOQ/multiple5. |
| F7 |0287003.PXCN/3A|1|30.22|30.22|[element142137125](https://in.element14.com/littelfuse/0287003-pxcn/fuse-atof-blade-3a/dp/2137125),**carried30Octallowance** because current fetch failed. Prior MOQ5. |
| F8 |0287005.PXCN/5A|1|36.22|36.22|[element142137127](https://in.element14.com/littelfuse/0287005-pxcn/automotive-fuse-5a-32v/dp/2137127),MOQ/multiple5; supersedes old33.71snapshot for this worksheet. |
| F9 |0287002.PXCN/2A|1|36.20|36.20|[element142137123](https://in.element14.com/littelfuse/0287002-pxcn/fuse-atof-blade-2a/dp/2137123),MOQ/multiple5. |

Buying5 of each of6PXCN ratings plus2 of7.5A costs1162.49 and receives32fuses:8used/24spares. That is initial cash, not336.45consumed board cost. With10holders, this subgroup's cash is1976.29 beforeGST/freight; allocated consumed cost is987.49 using8holders at81.38 plus336.45elements. Buying8holders instead costs2011.29cash and1185.25consumed.

The entire15-line group is about5943.73 initial cash under these exact MOQ assumptions: consumed4732.12 +826.04extra fuse inventory +342.27J6inventory +78.30IDCinventory -35.00holder-cash optimization. This is an arithmetic budget only: Phoenix0stock, unclosed J4male suffix, currency/tax/shipping and changing snapshots prevent a currently executable consolidated basket. A pragmatic initial-cash range is5900–6600 beforeGST/freight. It must not replace a cart quotation.

## Exclusions and handoff

- F1 contributes only its1720796 PCB interface here. External30A0498030.M fuse,04980900ZXT holder,1777833 cable plug/lugs/mounting are separate assembly items, not on-board parts; budget with the parent assembly package if required.
- J2/J3/J4/J6/J8/J9/J10 mates, IDC ribbon, crimp contacts, barrel cable to Waveshare, wire and strain relief are excluded; do not mistake header prices for complete harness prices.
- MOD1 retained XL4016 assembly and its two header interfaces are outside this report to avoid double-counting the other assigned agent. PCB-C switches/display/indicators and PCB-B/STM/Cytron/Orin are not PCB-A mounted-cost lines here.
- J7/J11/K2/RPRE1 areDNP; TP1-TP20 are bare copper; no purchased body costs added. Mounting holes alone are not fastener line items.
- No blanket inference of component qualification, footprint correctness, live stock or supplier purchase authority. All selected duty/thermal/polarity/DFM holds continue.

Only this new report written. No active project/library/board/memory edits or hardware activity.
