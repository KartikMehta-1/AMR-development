# PCB-A one-board component budget, 2026-10-30

Read-only analysis of the current saved canonical schematic. No design changes or purchases. Konnect exported `current-bom.csv` from `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch`, excluding DNP. Export succeeded and CSV readback contains 211 rows, including 20 copper-pad test points (no purchased bodies). This is a budget estimate, not a supplier quotation or released procurement BOM.

## Planning result

- Existing board-mounted selection, including eight replaceable branch fuses: **Rs16,000–22,000 before tax**; **about Rs19,000–26,000** if an illustrative 18% tax is added.
- Separately budget **Rs2,800–4,000 before tax** for mating plugs/housings/contacts and the external XL4016 arm converter assembly. This is an allowance, not a full harness quote.
- Combined component/assembly-item planning envelope: **about Rs19,000–26,000 before tax**, or **Rs22,000–31,000 with illustrative 18% tax**.
- External main fuse and holder are additional; the parent task is reviewing their cost. Fabrication, assembly labour/stencil, shipping/import charges, spare parts, enclosure, battery, computer, STM board, motor driver, arm, and inter-board electronics are excluded.

## Retrieved dominant-part prices

Single-piece catalogue prices in INR, treated as before tax for this calculation. Pages retrieved on 2026-10-30, but crawler snapshots range from today to several months old. Cart stock/checkout total and tax are unverified. No volume breaks assumed.

| Item / schematic refs | Qty | Unit Rs | Extended Rs | Source |
|---|---:|---:|---:|---|
| TDK i1C2W010A120V-001-R / MOD2 | 1 | 4,899.40 | 4,899.40 | [Mouser India](https://www.mouser.in/ProductDetail/TDK-Lambda/i1C2W010A120V-001-R?qs=iLKYxzqNS74jbHgDc5Ip9g%3D%3D) |
| TI TPSM63610RDFR / MOD3 | 1 | 1,481.03 | 1,481.03 | [DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPSM63610RDFR/17748341) |
| INA226AIDGSR / U1,U2,U7,U8 | 4 | 262.74 | 1,050.96 | [Mouser India INA226 listing](https://www.mouser.in/en/c/power/power-management-ics/?m=Texas+Instruments&series=INA226) |
| ACP331 / K3,K5 | 2 | 337.55 | 675.10 | [element14 India](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620) |
| CB1A-T-P-12V, schematic ACB36101 / K1 | 1 | 582.86 | 582.86 | [DigiKey India](https://www.digikey.in/en/products/detail/panasonic-industry/CB1A-T-P-12V/647036) |
| Keystone 3568 holders / F2–F9 | 8 | 105.98 | 847.84 | [element14 India](https://in.element14.com/keystone/3568/fuse-holder-0-8-x-2-8mm-pcb-mount/dp/2504685) |
| Bourns SRP1265A-330M / L4 | 1 | 159.55 | 159.55 | [Mouser India](https://www.mouser.in/en/ProductDetail/Bourns/SRP1265A-330M?qs=7z%252BmIopC6%2FLdNy531NHhxQ%3D%3D) |
| TPS259480LYWPR / U9 | 1 | 186.78 | 186.78 | [DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS259480LYWPR/22106851) |
| **Retrieved board-part subtotal** | | | **9,883.52** | |

Retrieved subtotal covers 19 actual purchased parts and roughly 45–62% of the estimated board-component cost. TDK plus TI converter modules alone total Rs6,380.43 before tax. Prices for the exact selected INA226 suffix and TPSM module had stock/lead-time limitations in the retrieved snapshots; do not infer immediate availability.

## Explicit unpriced allowances and assembly accounting

| Additional board items | Allowance Rs, before tax | Basis |
|---|---:|---|
| Four Phoenix1720796 headers: F1, J2, two in MOD1 carrier | 1,200–1,800 | Exact part currently listed [Mouser US at USD3.71](https://www.mouser.com/ProductDetail/Phoenix-Contact/1720796?qs=247rt3TV2s67LEA3FU6sPw%3D%3D); Indian single-piece price not retrieved. This is an INR allowance, not an exchange-rate quote. |
| Eight Eaton ATM branch fuses | 2,500–4,000 | Selected counts: ATM-1 x1, ATM-15 x2, ATM-7-1/2 x2, ATM-3 x1, ATM-5 x1, ATM-2 x1. [ATM-1 Rs494.79](https://www.mouser.in/en/ProductDetail/Bussmann-Eaton/ATM-1?qs=sGAEpiMZZMsIz3CjQ1xegbAElYHHNH8vK8kVlXto3temphubDCn0Kw%3D%3D), [ATM-15 Rs416.51](https://www.mouser.in/en/ProductDetail/Bussmann-Eaton/ATM-15?qs=GM6gGTqOQCtX1HF6g1uhDw%3D%3D) are anchors; remaining fuse prices not individually verified. |
| Remaining shunts, connectors, ICs, MOSFETs, diodes, caps and resistors | 2,400–6,300 | Explicit engineering allowance; includes RSH1 CSS4J-4026R-1L00F and three Vishay WSK2512 shunts. No individual quote claimed. |
| **Subtotal with retrieved parts** | **15,983.52–21,983.52** | Rounded to Rs16k–22k above. |

The shunt exact selected suffix is independently listed by [Mouser](https://www.mouser.com/es/ProductDetail/Bourns/CSS4J-4026R-1L00F?qs=Uem7cGQRk%252BrMsvr8dze9Iw%3D%3D), with alternative-package listing showing USD2.19. It is retained in the unpriced INR allowance.

**Mating parts are separate:** Phoenix1777833 is [Rs416.58 each at DigiKey India](https://www.digikey.in/en/products/detail/phoenix-contact/1777833/4090213); four mates therefore total Rs1,666.32 before tax. Allow another Rs700–1,500 for remaining connector mates/contacts, and Rs400–800 for XL4016 module/support. Total Rs2,766–3,966, rounded to Rs2,800–4,000. Harness wire, special tooling, coding accessories and fabrication labour remain unquoted. F1's two positions are both positive fuse-loop conductors.

MOD2/MOD3 now mount directly on PCB-A; do not add their retired daughtercard connectors. MOD1 remains an external XL4016 assembly with two physical1720796 headers represented by one schematic symbol. Those two headers are counted once in the four-header allowance. The eight3568 holders must be counted in addition to the eight fuse elements; schematic fuse rows alone do not purchase the holder.

Bulk packaging can reduce fuse cost without implying a circuit redesign: the ATM-15 page separately lists BK/ATM-15 at Rs199.41, compared with Rs416.51 for ATM-15. This price difference needs exact packaging/quantity confirmation before purchasing. No generic-fuse substitution assumed here.

## Checks and limitations

- `git status --short --untracked-files=all`: inspected; repository contains extensive existing user/untracked work. No source changed.
- `python agent_harness/software/validate_context_memory.py`: ran; reported changed electrical/context sources. Used current root BOM rather than historical handoff for selected parts. No hashes refreshed.
- Konnect `list_toolboxes`: succeeded; `export_bom` succeeded; imported CSV and checked selected major MPNs/counts. Only analysis CSV and this note created under the assigned diagnostic folder.
- No ERC/DRC, physical fit, ratings, manufacturing release, procurement authenticity or live hardware tests were needed or performed for this cost estimate.
- Confidence: medium for budget scale and dominant selected parts, lower for delivered one-off total. Main uncertainty is passives/support parts, supplier split/minimum-order spend, exact connector mates and freight/import handling.
- Next handoff: coordinator combines this current-selection budget with the separate main-fuse cost proposal; any redesign or purchase remains a separate action.
