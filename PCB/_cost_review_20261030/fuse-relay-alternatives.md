# Fuse and relay cost alternatives, 2026-10-30

Research/proposal only. No KiCad changes, purchase, energizing or hardware test. Based on current `current-bom.csv` and `estimate.md`; current control architecture preserves independent emergency interruption and separate motion permission. All ampere ratings below retain the present provisional values, not newly qualified ratings.

## Recommendation

Replace expensive retail-pack Eaton fuse sourcing first. Genuine Littelfuse ATOF 287 parts give a credible roughly Rs334 consumed fuse-element budget for all eight branches, versus the previous Rs2500–4000 allowance. Use rated ATO holders and revise footprints only in a separately authorized design task. Keep the present Panasonic relay group for the initial budget: credible ready-to-buy cheaper relays with equivalent DC interruption, hot-coil and mechanical evidence were not established in this focused search.

## Exact branch candidates and Indian listings

Prices are retrieved catalogue snapshots, generally net of GST; shipping, payment, stock and delivered cart are not verified. Several pages contain older crawler snapshots. Minimum order spend differs from consumed board cost.

| Refs | Candidate | Consumed qty | Unit Rs | Listing / MOQ |
|---|---|---:|---:|---|
| F2 | Littelfuse 0287001.PXCN, 1A | 1 | 32.94 | [element14 India](https://in.element14.com/littelfuse/0287001-pxcn/fuse-atof-1a-32vdc-fast-acting/dp/2137122), minimum/multiple 5; SG/UK stock listed |
| F3,F6 | Littelfuse 0287015.PXCN, 15A | 2 | 35.42 | [element14 India](https://in.element14.com/littelfuse/0287015-pxcn/automotive-fuse-15a-32v/dp/2137129), minimum/multiple 5; SG/UK stock listed |
| F4,F5 | Littelfuse 028707.5L, 7.5A | 2 | 64.97 | [DigiKey India](https://www.digikey.in/en/products/detail/littelfuse-inc/028707-5L/3672105), qty1 price; qty5 Rs53.508 each; stock listed |
| F7 | Littelfuse 0287003.PXCN, 3A | 1 | 30.22 | [element14 India](https://in.element14.com/littelfuse/0287003-pxcn/fuse-atof-blade-3a/dp/2137125), minimum/multiple 5; SG/UK stock listed; snapshot relatively old |
| F8 | Littelfuse 0287005.PXCN, 5A | 1 | 33.71 | [element14 India](https://in.element14.com/littelfuse/0287005-pxcn/automotive-fuse-5a-32v/dp/2137127), minimum/multiple 5; SG/UK stock listed |
| F9 | Littelfuse 0287002.PXCN, 2A | 1 | 36.20 | [element14 India](https://in.element14.com/littelfuse/0287002-pxcn/fuse-atof-blade-2a/dp/2137123), minimum/multiple 5; SG/UK stock listed |

Consumed element total: **Rs333.85**. Buying minimum five of each of the five PXCN ratings plus two 7.5A elements costs **Rs972.39 before GST/freight**, receiving 27 fuses with 19 spares. Buying five 7.5A parts instead costs Rs1109.99 total, 30 elements. These totals do not include holders.

[Manufacturer ATOF datasheet, revised 2025-02-04](https://www.littelfuse.com/assetdocs/littelfuse-datasheet-287-atof?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40) identifies 32VDC, 1000A interruption at 32VDC, and the exact 0287 family. Its curve permits up to 5 seconds opening at 200% rated current; 7.5A typical I2t is 60 A2s and 15A 340 A2s. Same nominal amperes do not establish drop-in protection equivalence to Eaton ATM. Compare fault current, wire/copper withstand, startup pulses, hot derating and selectivity before release. ATO is larger than MINI and requires different holders/pad geometry. The Littelfuse 297 MINI family does not provide a listed 1A rating in its selection guide, so all-eight MINI substitution is not assumed.

## Holder options

- **Littelfuse 178.6165.0001** is the credible standard ATO PCB holder candidate. [Maker datasheet mirrored by Mouser](https://www.mouser.com/datasheet/2/240/Littelfuse_Fuse_Holder_ATO_FLR_pcb_Datasheet-2584306.pdf) distinguishes **22.5A continuous / 30A maximum**, with four-pin terminal sets. It is a branch-holder candidate; it is not a 30A continuous main-path solution. The smaller 178.6164 is only **11A continuous / 15A maximum**, so do not choose it indiscriminately for F3/F6.
- Coordinator has a prior Robu Rs95 quotation for 178.6165.0001. [Robu exact product](https://robu.in/product/178-6165-0001-littelfuse-178-6165-0001-fuseholder-automotive-blade-1-fuse-80-vac-80-vdc-ato-solder/) resolved but exposed no price/stock to this web reader; **Rs95 remains coordinator evidence, not independently reconfirmed here**. At that price eight holders cost Rs760, and consumed fuses+holders cost **Rs1093.85**, saving **Rs2253.99–3753.99** against Rs3347.84–4847.84 current branch allowance. First-order cash including MOQ spares is Rs1732.39 before GST/freight.
- Same holder at [element14 India](https://in.element14.com/littelfuse/178-6165-0001/fuse-holder-pcb-ato-blade-32v/dp/310499) lists Rs471.94 qty1, Rs406.36 qty5: eight at this pricing are not an economical substitution. Confirm supplier and unit/pack interpretation before budgeting.
- Generic Robu medium/small holders at coordinator's Rs29/Rs19 are cheap **unqualified candidates**: no traceable continuous rating, contact material/temperature-rise curve or credible hot interruption assembly evidence was established. Their cost cannot be presented as an accepted saving on the current protected branches.

## Relays: price opportunity exists, equivalent replacement not established

Current group is K1 ACB36101/CB1a-T-P-12V Rs582.86 plus two ACP331/CP1a-12V Rs337.55 each = **Rs1257.96 before GST**. [ACP331 stock/price](https://in.element14.com/panasonic/acp331/relay-automotive-spst-no-14vdc/dp/2503620) lists 128 in stock, minimum one, 4–6 working days from UK stock. Existing relays still have project-specific pickup, thermal and interruption holds; retaining them is not release approval.

| Candidate | Listed India cost | Assessment |
|---|---:|---|
| Goodsky GU-SH-112D | [Rs175 ex GST / Rs206.50 inc GST, stock listed](https://www.electroelectronics.com/product/goodsky-spst-relay-gu-sh-112d) | Plausible low-cost research candidate. Seller calls it SPST, but exact GU-SH-112D without M is Form C in maker ordering code. Maker GU-D NO contact is 20A at 30VDC **resistive**, versus GU-DM SPST 30A resistive. Therefore the listing's 30A headline is insufficient. |
| Goodsky GU-SS-112DFS | [Rs105 listed](https://metroekart.com/index.php/product/1-pole-industrial-relay-pcb-relays-model-name-number-gu-ss-112dfs-voltage-12vdc/) | Quick-contact/flanged variant; listing contains unrelated Arduino boilerplate, lacks reliable tax/stock evidence. Different fit, no verified savings approved. |
| Hongfa HF32F/012-ZS3 | [Rs64.68 ex GST / Rs76.32 inc GST; 50 listed](https://www.dnatechindia.com/hongfa-relay-supplier-india.html?limit=20&order=ASC&page=3&sort=p.model) | Generic small PCB relay; insufficient DC motor/inrush and emergency-interruption evidence for these power paths. Not a replacement recommendation. |
| Hongfa automotive HFV4/012-1H1G | [TME India specification](https://www.tme.com/in/en/details/hfv4_012-1h1g/automotive-electromagnetic-relays/hongfa-relay/) | Automotive DC candidate family, but exact listing withdrawn, socket mounting, no usable current price. Exact PCB suffix and commercial supply need a separate RFQ. |

[Goodsky primary GU datasheet](https://www.goodsky.com.tw/uploads/relay/general_purpose_relay/GU_relay.pdf) gives 12V coil 155ohm/0.93W, -25 to +55C ambient, and electrical life at resistive load. The project's proposed 60C local electronics air screen already exceeds that published ambient range. Its 80%-nominal pull-in limit at 20C and 150% coil allowance for short time do not establish hot pickup or continuous operation at charged-pack voltage. No DC motor interruption rating was established. Avoid counting Rs733 saved by replacing all three with Rs175 parts: this is arithmetic for an unaccepted redesign, not a recommendation. A genuine automotive DC relay can be cheaper, but select on locked rotor/capacitive inrush, fault break at pack voltage, coil suppression/release time and contact weld behavior, not a resistive current headline.

## Main fuse

No cheaper **qualified Indian delivered** main fuse/holder pair was established beyond the coordinator's MAXI candidate. [RoboticsDNA generic 30A MIDI](https://roboticsdna.in/product/30a-midi-ans-bolt-on-fuse-32v-dc-marine-grade-automotive-and-boat-power-protection/) is Rs54 inclusive GST, stock listed; no manufacturer MPN, current-time curve or breaking capacity was supplied, so do not select it on price for the battery main. [MTA MIDIVAL 30A at TME India](https://www.tme.com/in/en/katalog/car-audio_71/p%2Cmta_651/) lists USD0.53 qty2, manufacturer MIDIVAL 30A, but holder and delivered Indian total remain unquoted. A 22.5A continuous ATO holder must not replace a 30A main holder. Main fuse current, short-circuit interruption capability and hot margin remain provisional; do not increase fuse amperes merely to solve nuisance trips.

## Evidence and handoff

- Read electrical role/skill, team/delegation policy, common context, electrical handoff, collateral index and current control/power/connector/build documents. Extensive pre-existing Git changes preserved; only this proposal note is assigned for writing.
- `python agent_harness/software/validate_context_memory.py`: **FAIL**, stale hashes in electrical and shared sources. Current role/skill and current BOM/docs were inspected; no snapshot changed.
- Web comparisons and arithmetic are research evidence. No ERC/DRC, footprint qualification, simulation, test or hardware-readiness claim. No CAD edits or purchases.
- Next coordinator handoff: combine roughly Rs2.25k–3.75k branch saving, conditional on Rs95 rated holder quote, with converter/connector savings. Retain relays in the initial economical baseline; only a separately scoped source/rating/footprint review can accept alternatives.
