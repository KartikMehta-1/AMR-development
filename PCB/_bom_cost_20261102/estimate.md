# PCB-A current parts budget — 2026-11-02

**Budget approximately ₹11,000 before GST for components consumed by one current PCB-A. Allow ₹10,000–13,000 for planning, or approximately ₹11,800–15,340 with illustrative 18% GST.** Bare-board fabrication, assembly/stencil, freight, spare inventory and off-board assemblies are additional. This is an indicative component budget, not a supplier quotation or a delivered cart total.

## Current design basis

Konnect exported the current canonical schematic successfully to `current-bom.csv` in this directory: **221 rows, 4 DNP and 20 bare-copper test pads**. The coordinator's current `../_mod3_caps_3d_20261102/capacitors/after.net` independently contains 221 components and 149 nets. Current BOM SHA256: `8f4de923df1f104819c707c33a535f8367a902f44e863d917665fe2add6c3fce`.

The 197 remaining schematic rows represent fitted components/interfaces. MOD1 represents **two** purchased terminal blocks; eight branch fuse holders must be added to the eight fuse elements. This gives approximately 206 physical component pieces consumed, with quantity breaks/spares accounted separately from fitted cost.

- Orin uses direct battery feed and U14 TPS259824LNRGER protection. No TDK converter or LM51551 boost assembly is charged.
- MOD3 is TPS56837RPAR. C61/C62 are absent; C59/C60 are the two remaining GRM32ER71E226KE15L output capacitors.
- J2 is Würth 691218410002. J3/J4/J6 use 691137710002; MOD1 uses **two more** of the latter, giving **five** small blocks total. These fixed terminals require no mating plugs.
- F1 remains the **Phoenix 1720796 interface for the external MIDI loop**. The proposed PCB MAXI fuse/holder is not present and is not credited as an implemented saving.
- Seven premium TNPU resistors R43–R49 remain selected. The cheaper precision resistors in the new USB converter do not replace this separate existing group.

## Component group budget, before GST and freight

| Group | Budget INR | Basis / allowance |
|---|---:|---|
| Relays, connectors including MOD1's two blocks, four shunts, eight branch fuses and eight holders | 4,400–5,200 | Derived centre ₹4,629.84 from the 31 October detailed worksheet, replacing J2/J3/J4/J6 and adding the two MOD1 blocks at current selected terminal prices |
| Fourteen U-reference ICs plus MOD3 controller | 2,000–2,300 | Twelve physical ICs have carried catalogue anchors totalling ₹1,863.63; U11/U12/U13 covered by the remaining allowance |
| L4 and L5 inductors | 500–650 | Carried exact anchors ₹159.55 + ₹413.81 = ₹573.36 |
| Fifty capacitors | 1,050–1,650 | Four 10 µF/50 V Murata, two 22 µF/25 V Murata, three 10 µF KEMET and remaining electrolytics/MLCCs; reduced from the previous 52-capacitor budget |
| Eighty non-shunt resistors | 1,200–1,800 | Includes the seven still-selected premium TNPU parts, other precision/current-setting values and ordinary/high-power resistors; not all values individually quoted |
| Thirteen transistors and twelve diodes/LEDs | 300–600 | Explicit engineering allowance |
| **Group sum** | **9,450–12,200** | Use the rounded ₹10–13k planning budget above to retain procurement uncertainty |

All components are included either in a catalogue-based group or an explicit allowance; unpriced parts are not treated as free. Confidence is medium for budget scale and lower for first-order delivered spend. This is not passive-by-passive price closure.

## Principal cost drivers and price evidence

Most prices below were researched on **2026-10-31** in [the prior estimate](../_bom_cost_20261031/current-estimate.md) and [its power/connector worksheet](../_bom_cost_20261031/power-connectors.md). Terminal selections/prices were recorded on **2026-11-01** in [the terminal review](../_terminal_simplification_20261101/selection-review.md). Targeted web checks on 2 November corroborated the small terminal, relay and premium-resistor price scale. Supplier crawler ages vary; none is a reserved checkout quotation.

| Driver | Indicative fitted cost INR | Exact basis / supplier link |
|---|---:|---|
| Three Panasonic relays | 1,685.74 | K1 ACB36101/CB1a-T-P-12V ₹582.86 carried; K3/K5 ACP331 ₹551.44 each, [element14 India](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620) corroborated on 2 November |
| Eight branch holders plus eight fuse elements | 1,185.25 | 8 × Keystone3557-2 at ₹106.10 = ₹848.80, [element14 India](https://in.element14.com/keystone/3557-2/fuse-holder-0-8x2-8mm-pcb-mount/dp/2292904); selected Littelfuse0287 mix ₹336.45 from the detailed worksheet |
| Four Kelvin shunts | 821.25 | CSS4J-4026R-1L00F ₹204.06; two WSK25125L000FEA at ₹212.10; WSK2512R0100FEA ₹192.99; carried 31 October Mouser anchors |
| Seven old premium TNPU resistors | Approximately 840–1,100, within resistor group | [Mouser India 10 kΩ selection](https://www.mouser.in/en/c/passive-components/resistors/film-resistors/thin-film-resistors-smd/?case+code+-+in=0805&pg=4&product+type=Thin+Film+Resistors&resistance=10+kOhms) still lists TNPU080510K0BZEA00 at ₹153.82 each. Other exact values use an allowance; no unimplemented substitution saving taken |
| Orin direct-feed protection U14 | 409.91 | TPS259824LNRGER, [DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS259824LNRGER/10273230), carried 31 October |
| USB controller MOD3 | 319.14 | TPS56837RPAR, [DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS56837RPAR/22107181), carried 31 October |
| USB inductor L5 | 413.81 | Würth744325330, carried 31 October anchor |
| Four INA226 monitors | 380.00 | 4 × ₹95 ex GST, [Evelta exact part](https://evelta.com/ina226aidgsr-current-monitor-regulator-high-low-side-10ma-10-vssop/), carried 31 October |
| Six new fixed terminal blocks | 351.30 | J2 ₹164.00 from [element14 India3768507](https://in.element14.com/wurth-elektronik/691218410002/terminal-block-wtb-2way-24-10awg/dp/3768507), plus five × ₹37.46 from [element14 India3767630](https://in.element14.com/wurth-elektronik/691137710002/tb-wire-to-brd-r-a-2way-12awg/dp/3767630). Retains the selected 1 November supplier basis; alternate distributor snapshots differ |

These driver lines overlap the group budget and must **not** be added again. Semiconductor anchors and the remaining groups are detailed in the linked prior worksheet.

The main hardware group's derivation is ₹4,732.12 − ₹306.90(old J2) − ₹73.65(old J3) − ₹35.00(old J4 allowance) − ₹38.03(old J6) + ₹164.00(new J2) + 5×₹37.46(new small blocks) = **₹4,629.84**. The two MOD1 blocks are included exactly once.

Relative to the 31 October group estimate, the connector changes save approximately **₹702–1,002** after replacing the old ₹600–900 MOD1-header allowance; deleting two output capacitors saves a further carried **₹145.36**. Combined reduction is approximately **₹850–1,150 before GST**. The much larger TDK/old USB converter savings had already been incorporated in the 31 October estimate and are not credited twice.

## Separate costs and current versus proposed work

- **Bare PCB fabrication and assembly:** unquoted. Board quantity, final stack-up/copper, process options, stencil and assembly service are needed for a meaningful total. Do not present the component figure as an assembled-board manufacturing quote.
- **Current F1 external assembly:** separate from the fitted Phoenix header included above. It still requires the exact MIDI fuse0498030.M, holder04980900ZXT, one1777833 mate, rated positive-loop wiring/lugs and support. Targeted current catalogue examples place the holder around ₹1,162–1,221 and the [1777833 mate at ₹416.58](https://www.digikey.in/en/products/detail/phoenix-contact/1777833/4090213), already **₹1,580–1,640 before the fuse and harness**. This is not a fully quoted assembly. The holder price is supported by [element14's MIDI498 catalogue](https://in.element14.com/c/circuit-protection/fuses-fuse-accessories/fuse-holders?product-range=midi-498-series). The proposed MAXI replacement is excluded until actually applied.
- **Other mates/harness:** J1 battery mate, J8/J10 IDC cable ends/ribbon, J9 mating housing/contacts, wires/ferrules, strain relief and labour remain additional. The former four-Phoenix-mate allowance is obsolete: J2/MOD1 no longer need Phoenix mates. Do not charge these retired mates again.
- **MOD1 arm converter:** existing REES52 XL4016E1 assembly may be reused for ₹0 additional purchase. A carried REES52 replacement-family reference is approximately ₹139–209, with exact installed board revision, cooling and support still unqualified. It is off-board; the two fitted terminal blocks are already included above.
- **MOQ/spares:** branch-fuse rating packs alone previously added approximately ₹826 over consumed cost. Buying ten holders at ₹81.38 each costs ₹813.80, cheaper cash than eight at ₹106.10, with two spares; this could reduce allocated holder cost by approximately ₹198. Do not count both price bases. Other supplier minimums, freight/import costs and spare inventory can increase first-order cash.
- Panel controls/display/PCB-C, Nucleo/PCB-B, battery, Orin computer, Cytron driver, arm and enclosure are outside this PCB-A component scope.

## Evidence and limits

Konnect `export_bom` succeeded and the CSV was read back; component counts, DNP exclusions, principal MPNs, remaining premium resistors and changed connectors/capacitors were checked. No native files or shared documents were edited. Only this estimate and its diagnostic BOM were created.

`git status --short --untracked-files=all` was attempted but blocked by Git's repository-ownership check in this execution context; no global safe-directory configuration was changed. The assigned diagnostic directory was new. `python agent_harness/software/validate_context_memory.py` ran and **failed** on changed source snapshots. Current electrical role/skill and the fresh schematic export were used; no hashes/context were rewritten. No ERC/DRC, assembly quote, purchasing action or hardware test is implied by this cost refresh.
