# PCB-A cost reduction proposal — 2026-10-30

Status: researched alternatives, not an approved replacement BOM. No KiCad changes, purchases or hardware tests. Current-selection baseline is [estimate.md](estimate.md), with the saved schematic export in [current-bom.csv](current-bom.csv). Specialist evidence is in [converter alternatives](converter-alternatives.md) and [fuses/relays](fuse-relay-alternatives.md).

## Recommended direction

Retain the power/safety functions and four monitoring channels. Lower cost first through local sourcing of identical parts, then replace expensive converter modules with circuits based on branded controllers, and simplify connectors and fuse sourcing. Keep the current Panasonic relays during this pass. Lower specification is an option where requirements allow it, but several large savings do not need a functional reduction.

User authorized finding alternatives and accepting some lower specifications to achieve drastic component-cost reduction. This proposal does not silently approve a changed compute power limit, remove USB audio reserve, or implement a new architecture.

All prices below are INR for prototype quantities, normally before GST/shipping. Retrieved listings are catalogue evidence, not verified checkout totals. Stage costs are explicitly engineering allowances; exact supporting parts remain to select.

## Candidate decisions

| Block | Earlier selected cost | Lower-cost direction | Proposed cost | Work / status |
|---|---:|---|---:|---|
| Four INA226 ICs | 1,050.96 | Same INA226AIDGSR, Evelta | 380 total | Supplier change only; retain all four telemetry channels. |
| U3 logic IC | 610.50 | Same TI LM2596SX-5.0/NOPB, Evelta | 141.74 | Supplier change only. Prefer this before reworking an already laid-out regulator. |
| Eight branch fuse elements | 2,500–4,000 allowance | Littelfuse ATOF 0287, same provisional ampere ratings | 333.85 consumed | Larger ATO size; compare time-current curves, hot derating and interruption before selection. Minimum initial purchase is 972.39 including 19 spare elements. |
| Eight branch holders | 847.84 | Littelfuse 178.6165.0001 | 760 budget | Uses Robu's 95-per-piece listing as a conservative allowance before any additional tax; exact tax/unit/stock must be confirmed. 22.5 A continuous, 30 A maximum. Not a main F1 holder. |
| USB converter | 1,481.03 for TPSM63610 alone | TI TPS56837RPAR, external inductor | 600–900 complete-stage allowance | IC listing 319.10. Retains 8 A converter target and speaker reserve; U9's separate nominal 6 A path remains. New circuit, footprint and layout. |
| Orin converter | 4,899.40 for TDK i1C alone | TI LM51551DSSR boost controller with external power components | 1,000–1,800 complete-stage allowance | IC listing 214.31. Proposed 19 V / at least 75 W target, pending actual carrier requirement and low-battery/hot qualification. New circuit, not a drop-in. |
| Three ordinary Phoenix power interfaces | 900–1,350 of four-header allowance | AMASS PCB power connectors plus appropriate wire mates | About 141 PCB-only example; allow margin for final variants | Example: two XT60PW at 53 and one XT30PW at 35. Select exact genders/rail coding and support. F1's separate positive-only fuse loop is excluded from this substitution. |
| J10 40-pin header | 453.79 | Locally sourced keyed 2x20 IDC box header | 10–50 budget | KTRON listing 10.90 including GST, MOQ 2. Candidate only: drawing, numbering, power contact/cable drop, mating housing and retention checks required. Do not substitute unshrouded loose Dupont wiring. |
| Relays K1/K3/K5 | 1,257.96 total | Retain Panasonic for now | 1,257.96 | Lower-priced candidates did not establish the required DC interruption and warm-enclosure operation. |
| Main F1 | External MIDI loop, header and mate | Separate main-path selection | Not reduced in this estimate | Do not use the 22.5 A branch holder or bridge RAW+ and FUSED+. Existing MAXI candidate is a separate cost/thermal/footprint decision. |

The AMASS example is a costing pattern, not a frozen connector assignment. Different supply voltages must be difficult to cross-connect; labels/colour alone are insufficient. A powered connector should have protected contacts. Exact parts, keying, strain relief and board support must be reviewed. F1 has two positive nodes, so a conventional two-pole positive/negative XT60 assignment is inappropriate for its existing loop.

## Price evidence for coordinator-owned comparisons

- [Evelta INA226AIDGSR](https://evelta.com/ina226aidgsr-current-monitor-regulator-high-low-side-10ma-10-vssop/): 95 ex GST / 112.10 inc GST each; four cost 380 ex GST. Saving 670.96 against the earlier 1,050.96 quotation.
- [Evelta TI LM2596SX-5.0/NOPB](https://evelta.com/lm2596sx-5-0-nopb-5v-3a-simple-switcher-step-down-regulator-ic-to-263-5/): 141.74 ex GST / 167.25 inc GST. Saving 468.76 against 610.50. Stock text is inconsistent across page snapshots; confirm before ordering.
- [Evelta AMASS XT60PW](https://evelta.com/amass-xt60pw-f-xt60pw-m-connector-plug-male-female/): 53 ex GST per selected connector, not a guaranteed male/female pair. [XT30PW](https://evelta.com/amass-xt30pw-f-xt30pw-m-connector-plug-male-female/): 35 ex GST per connector. Exact suffix and gender matter.
- [Evelta AMASS XT60H wire mate](https://evelta.com/amass-xt60h-m-xt60h-f-connector-plug-male-female/): 34 ex GST per selected connector. Mates are additional to PCB headers. Three ordinary wire mates could be around 100–150 rather than three Phoenix1777833 at 416.58 each; no saving on F1's retained mate is assumed.
- [AMASS manufacturer catalogue mirrored by Evelta](https://evelta.com/content/datasheets/515-amass-connectors.pdf): identifies PCB/wire families and drawings. Catalogue maximum-current conditions are not warm-board qualification. Seller name XT60 does not mean 60 A continuous.
- [KTRON KSTC0495 keyed 40-pin box header](https://www.ktron.in/product/40-pin-box-header/): 10.90 inc GST, minimum two. It is a generic candidate without a verified manufacturer drawing in this pass, not a released Molex cross-reference. [Rajiv Electronics RCT-211](https://rajivelectronics.com/product/40-pin-frc-idc-box-header-straight-male-connector-20x2-pin-2-54mm-pcb-header-40-pin-idc-header) lists another generic straight 40-pin box header at 8 ex GST / 9.44 inc GST.
- [Robu holder category](https://robu.in/product-category/fuse-holders/): 178.6165.0001 listed at 95, generic medium holder at 29. The 29 part is not accepted here without rating and drawing evidence. [Manufacturer holder datasheet](https://robu.in/wp-content/uploads/2024/06/310499.0.pdf) distinguishes continuous from maximum ratings for the branded part.

Full exact fuse ratings, prices/MOQs, primary datasheet and converter listings are in the two specialist notes. No supplier order, authenticity audit or delivery guarantee was performed.

## Cost model and target

The earlier 16,000–22,000 board-component estimate was not a fully quoted BOM: it included a 2,400–6,300 allowance for remaining parts. Do not convert a replacement IC's price into a claimed finished converter price.

For the same major cost groups, the earlier basket is approximately 14,301–16,401: TDK converter, USB module, logic IC, four monitoring ICs, branch fuses/holders, four Phoenix headers, three relays and J10. The candidate basket is approximately 4,925–6,215 using the integrated Orin stage at 1,000–1,800; USB at 600–900; four INA226 at 380; logic IC at 141.74; branch fuses/holders at 1,093.85; three AMASS board connectors at 141 plus retained F1 Phoenix at 300–450; retained relays at 1,257.96; and J10 at 10–50. These allowances include new converter supporting parts and do not credit removal of all old support components.

**Working target: about 8,000–12,000 for PCB-A board components before tax**, conditional on completing the converter, fuse and connector redesign and quoting the remaining BOM. This is a roughly 40–60% reduction target at comparable planning points, not a supplier quote or guaranteed saving. A major additional surge stopper, fault disconnect, heatsink or fan could increase cost. If the TDK stage remains, do not claim its saving: a roughly 11,000–16,000 interim board-component envelope is more appropriate.

Board fabrication, assembly/stencil, mating cable assemblies, external main fuse/holder, external XL4016 module/support, freight, spare quantities and other robot boards remain separate. Mating-plug savings are shown separately above and are not included twice in board-only savings. First-purchase cash will exceed consumed one-board BOM where MOQs apply.

## Engineering gates and order

1. Record same-MPN local supplier choices and confirm stock/unit/tax. These are the first approximately 1,140 of savings, with no component-function change.
2. Confirm the actual Orin carrier's electrical identity and input limits from a label/manual. Existing OS strings/CAD filenames do not establish this. Do not approve direct battery power on that basis. A lower compute power mode is an explicit future trade-off, not assumed here.
3. Choose the Orin topology. A 19 V target above an 11–14.6 V battery range needs boost, not buck-boost. LM51551 is a plausible branded design starting point; its external switch/inductor/diode, current limit, loop stability, startup/OVP and output fault disconnect must be designed. A boost controller stopping does not isolate its input-to-output diode path; initial output-capacitor charging through that path also needs review. Qualification target remains at least 75 W continuous at the defined worst case, not a generic module's printed wattage. If the actual carrier/jack is limited to 20 V / 4.2 A, nominal 19 V leaves little overshoot margin and the existing 90 W transient reserve would require 4.74 A: that reserve must be reconciled with the real input interface.
4. Build the USB TPS56837 design while retaining the USB protection path and allocation. Avoid the cheaper 17 V-input AP62800 as the first choice without a proven transient clamp. The existing 8 A converter target does not raise U9's nominal 6 A path limit.
5. Map all eight ATOF ratings, curves and ATO holders; update larger footprints and service spacing. Do not increase fuse amperes to avoid nuisance trips. Main F1 remains a separate review.
6. Select exact AMASS and keyed signal connector assemblies, with distinct rail coding, pin mapping and retention. Preserve main/drive/arm emergency controls and all downstream protection.
7. Recalculate a complete candidate BOM with consumed and minimum-purchase quantities, then implement native KiCad changes as one controlled revision. Reuse existing sheets, board outline, mounting holes and accepted architecture; a full restart is unnecessary.

Independent safety review agreed with immediate supplier-only savings, retained relays, branch-only use of the 22.5 A holder, USB output-path limits and the conditional nature of Orin savings. It did not certify replacement circuits. Context hash validation reported changed sources; current BOM and requirements governed this review. No snapshot hashes were refreshed. Research/price arithmetic is separate from ERC, DRC, circuit simulation and supervised hardware testing; none of those design/physical validations was performed for these proposals.
