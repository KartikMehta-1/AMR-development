# Lower-cost PCB-A converter proposals, 2026-10-30

Research/proposal only. No schematic, PCB, canonical document, purchase, runtime or hardware changes. Saved task requirements were refreshed from `PCB_A_DEVICE_POWER_BUDGET.md`, component closure, India-parts selection, and `docs/architecture/jetson_orin_nx_device_profile.md`. Parent is separately checking supplier-only savings. Installed-stage figures below are engineering component allowances, not completed BOM quotations; fabrication/assembly, labour, freight and qualification are excluded.

## Recommended direction

1. Keep U3's exact TI LM2596 if the coordinator's cheaper same-part Evelta source is confirmed. A new AP63205 stage is optional size/efficiency improvement, not the first cost action after same-part sourcing.
2. For USB, evaluate **TPS56837RPAR 8A synchronous buck** first. It retains the existing 8A converter-reserve target and 4.6A allocation while costing much less than the TPSM integrated-inductor module. The discrete inductor and PCB design replace the expensive module's integration.
3. For Orin, identify the carrier before selecting topology. **Direct protected battery** may eliminate MOD2 if the actual carrier accepts the complete battery/transient range and input current. Otherwise evaluate an **integrated PCB-A19V boost-only stage using TI LM51551DSSR** first: buck-boost is unnecessary for the defined11–14.6V range. The anonymous150W-labelled module below is only a low-cost comparison/evaluation lead, not the preferred final integration.

## Actual requirement baseline

| Branch | Current source allocation/target | Proposal consequence |
|---|---|---|
| Battery | 12.8V 4S LiFePO4; use approximately11–14.6V for screening; local electronics60C / exterior40C provisional | Loaded minimum, transients and BMS limits unverified. A normal voltage window is not a surge envelope. |
| Logic | 5V,1.28A allocated;2A continuous design target | Cheap branded2A synchronous regulator can meet the paper allocation; final assembled thermal performance remains unverified. |
| USB | 5V,4.6A allocated including2A future audio;8A converter reserve; present U9 nominal6A | Preserve8A converter target in preferred proposal.5A/6A alternatives explicitly reduce reserve. U9/connector/hub limits remain separate. |
| Orin assembly |63W allocated,75W continuous target,90W transient reserve | Installed carrier electrical identity is explicitly unknown.40W module mode plus23W other allowances is not measured demand. |

The repository device-tree OS string `NVIDIA Jetson Orin NX Engineering Reference Developer Kit` is not proof of carrier part number or electrical input rating. CAD naming is also insufficient.

## USB alternatives

| Candidate | Retrieved single-piece price | Estimated complete stage before tax | Fit / limitation |
|---|---:|---:|---|
| **TI TPS56837RPAR**,8A,4.5–28V input | [Mouser India Rs319.10](https://www.mouser.in/en/ProductDetail/Texas-Instruments/TPS56837RPAR?qs=ST9lo4GX8V2enNako9KoBQ%3D%3D); [DigiKey India Rs360.47](https://www.digikey.in/en/products/detail/texas-instruments/TPS56837RPAR/22107181) | **Rs600–900** | Preferred. Retains8A target; more transient headroom than17/18V candidates. IC+inductor/caps/feedback/soft-start parts, thermal layout and loop-response design needed. |
| **Diodes AP62800SJ-7**,8A,4.5–17V input | [DigiKey India Rs120.39](https://www.digikey.in/en/products/detail/diodes-incorporated/AP62800SJ-7/17139568) | **Rs400–700**, before any major new upstream surge-limiter circuit | Lowest-priced branded8A route found.17V operating input ceiling is tight against14.6V battery; must first establish a protection scheme whose worst-case overshoot remains within manufacturer limits. Existing TVS part name does not establish this. |
| **Diodes AP62600SJ-7**,6A,4.5–18V input | [Evelta Rs79.04ex /93.27inc](https://evelta.com/ap62600sj-7-6a-3-8v-18v-synchronous-buck-converter-ic-qfn-12/) | **Rs300–550**, before major new input surge protection | Reduced8Areserve to6A only;4.6A allocation leaves1.4A paper headroom. Do not silently claim unchanged specification. |
| **Diodes AP64500SP-13**,5A,3.8–40V input | [Mouser India Rs243.63](https://www.mouser.in/en/ProductDetail/Diodes-Incorporated/AP64500SP-13?qs=P1JMDcb91o4IZHHwLYiVQA%3D%3D) | **Rs450–750** | Good voltage headroom, but5A leaves0.4A against4.6A allocation. Only a deliberate reduced-reserve option. |
| **XL4015 adjustable module**,5A retailer headline | [Robocraze Rs112 including GST](https://robocraze.com/products/xl4015-dc-dc-step-down-adjustable-power-supply-module) | **Rs200–450** provisional including mounting/filter/setting support | Lowest simple module route; IC origin/passives and continuous warm-enclosure current not established. Cannot represent this as5A/60C proven. Use only with a separately approved reduced budget and measured thermal/transient evidence. |

[TI primary TPS56837 documentation](https://www.ti.com/product/TPS56837) establishes8A silicon capability,4.5–28V input and protection features. It does not qualify our PCB at60C. Allow roughlyRs150–250 for a suitable current-rated inductor,Rs100–200 for ceramic/bulk capacitors andRs30–80 for small support parts, plus margin, explaining theRs600–900 stage allowance. Retain U9 and the existing protected output function; converter OCP is not a replacement for downstream load/backfeed protection.

[Diodes AP62800 datasheet](https://www.diodes.com/datasheet/download/AP62800.pdf) establishes the17V input ceiling and8A design class. Its example5V stage uses1.2uH plus22uF input and four22uF output capacitors; these are a starting reference, not a final selection. Its40C/W reference thermal figure uses four-layer2oz PCB; manufacturer recommends2oz outer copper. These conditions cannot be transferred automatically to the current board. [AP62600 primary documentation](https://www.diodes.com/part/view/AP62600/) confirms18V and6A, correcting inconsistent retailer summaries.

Dropping USB to5A does not permit silently deleting audio/display allowance. Base peripherals total2.6A; a possible separate reduced-scope proposal is a3A operating cap with the2A future audio reserve removed/deferred, leaving0.4A margin. This is a changed requirement requiring explicit acceptance. The preferred8A TI design avoids that trade.

## Orin: eliminate or simplify the converter

### Direct battery is conditional on carrier and reduced-load limits

[NVIDIA P3768 carrier specification](https://developer.nvidia.com/downloads/assets/embedded/secure/jetson/orin_nano/docs/jetson_orin_nano_devkit_carrier_board_specification_sp.pdf) lists9–20V for its DC jack. [NVIDIA staff clarification](https://forums.developer.nvidia.com/t/power-supply-for-jetson-orin-nano/362326/5) also states4.2A DCJ_IN maximum and directs custom-carrier users to their manufacturer. The official PDF search excerpt was available, but its current signed-download redirect could not be fully fetched in this research pass.

If the actual board is this carrier/revision, battery11–14.6V lies within the nominal voltage range; **current still governs**. At11V and4.2A the ideal input limit is46.2W, before connector/wire margin and sag. The existing63W allocation requires5.73A at11V and therefore does not fit. Even a20W module plus the existing23W other allowances totals43W and leaves little margin;15W module plus23W is38W, still requiring verified startup/actual consumption. These are budget scenarios, not confirmed selectable/validated installed modes.

Thus direct feed could remove theRs4,899 TDK module and its trim/support parts, but only after exact carrier label/revision, input current/power-mode limits, connector, battery dips and bus transients are established. RetainF6, shunt monitoring, polarity protection, appropriate input filtering/OV/UV protection and graceful shutdown. Provisional direct-feed conditioning allowance **Rs200–600**, excluding any major new surge stopper. Net converter-component saving could be aroundRs4,300–4,700, conditional on these gates.

### If19V remains required, use boost-only rather than buck-boost

At battery11–14.6V,19V is always higher: a step-up stage can replace the buck-boost function. Example cheap locally listed module:

- [Robocraze150W-labelled10–32V to12–35V module](https://robocraze.com/products/150w-dc-dc-boost-adjustable-power-converter): **Rs175 listed**, tax basis not explicit in retrieved text;10A input/6A output retail headline. [DNA Tech India](https://www.dnatechindia.com/150w-dc-dc-boost-Converter-10-32V-to-12-35v-%206a-step-U-adjustable-power-supply-buy-in-india.html) lists the family at **Rs187ex /Rs220.66incGST**.
- These generic-family modules have no identified manufacturer-qualified continuous-output curve. [Robokits RKI-1308](https://robokits.co.in/power-supply/dc-dc-power-supply/stps2045ct-dc-dc-step-up-boost-converter-150w-10-32v-input-to-12-35v-output?cPath=12_679) explicitly says100W natural cooling,150W enhanced cooling and derating above40C; it also says no reverse-polarity or short-circuit protection. Retail pages contain inconsistent specifications, including impossible buck behaviour for a boost board. Treat all as sample-identification/evaluation leads, not accepted continuous ratings.
- Proposed complete module installation allowance **Rs500–1,000 before tax**: module approximatelyRs150–200, input/output filtering and secure settingRs100–250, protection/support and mechanical retentionRs250–550. Stronger output fault disconnection or forced cooling may increase this. Requires a supported carrier/landing or bracket and exact actual-unit inspection; screw terminals alone are not a qualified solder-down footprint.
-75W at11V and assumed90% efficiency is **7.58A input**;90W transient is **9.09A**. At75W and90% the converter dissipates **8.33W**, already a serious warm-enclosure heat load. Neither6A nor150W printed headline proves this at60C. Initial lower-power candidate screen: approximately40–50W output with documented airflow and a bounded compute budget, then qualification before accepting75W. Even that lower envelope is proposed, not measured.
- Output19V must match confirmed carrier input. At19V,75W is3.95A, inside a4.2A jack ceiling but with modest margin;90W would be4.74A and exceeds that ceiling. A carrier limited to4.2A therefore also requires reconciliation of the current90W reserve.

**XL4015/XL4016 buck-only boards cannot create regulated19V from11–14.6V.** Setting12V with one also cannot guarantee regulated12V when the battery falls to11V; dropout/headroom must be addressed. A direct compatible carrier or19V boost is the relevant cheap topology, not an arbitrary12V buck replacement.

### Preferred board-integrated19V proposal: TI LM51551DSSR

[TI primary LM51551 documentation](https://www.ti.com/product/LM51551) confirms a nonsynchronous boost controller using peak-current-mode control,3.5–45V normal operating bias range, external power MOSFET drive, programmable UVLO/soft start, feedback and power-good. Its1.5A figure is **gate-driver peak current**, not load-output rating. The controller's external MOSFET, inductor, rectifier, sense resistor and layout determine achievable load power. The manufacturer48W evaluation design is a starting reference, not evidence for our proposed75W/60C stage.

[Mouser India LM51551DSST page](https://www.mouser.in/en/ProductDetail/Texas-Instruments/LM51551DSST?qs=sGAEpiMZZMt1hubY80%2Fs8Ncl2sHGlOOHHI1R3o4unBRurSkPfUfzXQ%3D%3D) currently lists alternative packaging **LM51551DSSR atRs214.31**, in stock in the retrieved catalogue snapshot. Use that exact ordering suffix/quantity in a quotation, not the smaller-reel DSST price by assumption. LM51551 adds hiccup operation compared with LM5155.

Proposed complete converter/protection-component allowance **Rs1,000–1,800 before tax** for one board, excluding shared F6/shunt/output connector already counted elsewhere:

| Cost element | Before-tax allowance Rs |
|---|---:|
| LM51551DSSR controller, retrieved price |214.31|
| External low-loss MOSFET |80–180|
| Power inductor sized for low-input peak current and hot saturation |180–350|
| Rectifier with hot-current/voltage margin |60–130|
| Input/output capacitors with ripple/DC-bias allowance |140–260|
| Sense resistor, loop compensation, UVLO/soft-start/boot/support |80–160|
| Local fault-disconnect/filter/snubber provisions |200–500|
| **Rounded planning total** |**1,000–1,800**|

Only the controller price is quoted; other line items are explicit engineering allowances pending exact part selection. A full high-energy surge stopper, unusually large magnetics, heatsink or forced air could exceed the range. This still removes roughlyRs3,100–3,900 compared with theRs4,899 TDK module alone, before credit for old support parts.

The existing75W target means19V/3.95A output. At11V/90% assumed efficiency input is7.58A average; MOSFET/inductor peak exceeds this. A first design screen should investigate approximately10–12A peak capability and thermal/current-limit tolerances rather than call it a5A converter. The actual inductance, switching frequency and limits must be calculated. At90% efficiency,8.33W total loss remains; if efficiency improves to94%, loss is4.79W. Neither value is a measured result. Diode loss at about4A output alone could be roughly1.6–2.4W for an assumed0.4–0.6V drop; this motivates thermal copper and possibly a synchronous topology later if necessary.

The [TI datasheet](https://www.ti.com/lit/gpn/LM51551) specifically identifies boost's input-to-output path through the inductor and rectifier: switch current limiting/hiccup **cannot be treated as complete output-short isolation**. KeepF6 and engineer fault disconnection/coordination; turning the controller off also does not make its output electrically dead. Exact carrier overvoltage limit, no-load/startup overshoot, low-battery shutdown and current calibration remain open. This proposal preserves compute supply through e-stop; no automatic runtime/power-mode change is authorized.

With this preferred integrated boost route, USB8A TI stageRs600–900 and AP63205logicRs150–300, the revised combined three-stage allowance is **Rs1,750–3,000 before tax**, an apparent **Rs4,000–5,200 reduction** against the three original bare-device prices totaling aboutRs6,991. These are proposal-level component savings; same-part cheaper LM2596 sourcing remains the preferred low-effort logic action. The earlier anonymous-module savings scenario below is a comparison only and does not supersede this recommendation.

## Logic U3

[AP63205WU-7 at Evelta](https://evelta.com/ap63205wu-7-buck-switching-regulator-ic-2a-sot-23-6/): **Rs54.81ex /64.68incGST**; fixed5V2A synchronous buck,3.8–32V input per [Diodes primary datasheet](https://www.diodes.com/datasheet/download/AP63200-AP63201-AP63203-AP63205.pdf). Complete stage planning **Rs150–300 before tax** includes a current-rated inductor, input/output/boot capacitors and small support parts. This is appropriate to evaluate against1.28A allocation/2A target, subject to60C thermal/transient/layout design. It replaces the LM2596 circuit, footprint and compensation/passives; it is not pin-compatible. Reduced switch/diode losses and area may be useful but are unmeasured here.

The coordinator separately found exact existing TI LM2596SX-5.0/NOPB at approximatelyRs141.74ex rather thanRs611. Confirm that live source before a redesign: same-part sourcing saves aboutRs469 immediately, while AP63205's incremental IC-only saving versusRs141.74 is onlyRs86.93. That coordinator price was not independently retrieved in this packet.

## Savings and next handoff

Original quoted bare devices MOD2+MOD3+U3 total approximately **Rs6,991**. A conditional boost-module pathRs500–1,000 + USB8A TI discrete stageRs600–900 + logicAP63205stageRs150–300 totals **Rs1,250–2,200**, including estimated local support parts but excluding additional system-level protection/cooling work. The apparent reduction is around **Rs4,800–5,700** versus the three original bare-device prices. This conservative comparison does not add removed old support-part savings, but is still not a released redesigned BOM. Keep protection/additional qualification cost visible.

Next owner: coordinator selects cost-reduction scope; electrical owner first resolves actual carrier identity and allowed compute mode, then develops one converter proposal with exactL/C/protection/thermal design. Preserve8AUSBreserve unless an explicit reduced specification is accepted. Software/runtime owner coordinates any Orin power-mode restriction. Native implementation, samples and bench tests are separate authorized tasks; no hardware tests were run here.

Validation: current requirements read; web prices and manufacturer feature ranges retrieved; input-power arithmetic performed; no physical continuous-current/temperature/EMI/inrush evidence. Only this analysis file written in the assigned scope.
