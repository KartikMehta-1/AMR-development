# Fixed-terminal selection review — 2026-11-01

Status: independent selection proposal for the coordinator; no native KiCad, harness, firmware or physical hardware changes. Sole authorized output of this reviewer is this report. Parent owns implementation and shared documents.

## Recommendation

Apply **J2 → Würth 691218410002** and **MOD1 → two Würth 691137710002 blocks**. Also apply **J6 → 691137710002** if fixed-wire service is acceptable under the user's request; that is an appropriate power-only simplification. Keep other interfaces in this pass. The exact 5.00 and 7.62 mm parts need their own verified footprints; neither is a generic interchangeable pitch placeholder.

This is a practical prototype component selection, not hot-current, fault-coordination, vibration, manufacturing or energizing approval. Do not hold all CAD work waiting for unavailable prototype measurements, and do not represent those measurements as completed.

| Ref | Current exported identity / function | Decision and reasoning |
| --- | --- | --- |
| J2 | Phoenix 1720796; drive output, F3 provisional 15 A | Replace with 691218410002 fixed two-way terminal. Its 30 A catalog class provides materially better starting margin than the proposed 16 A part for the combined motor branch. Actual running/startup/regenerative/fault current remains unmeasured. |
| MOD1 | Two Phoenix headers in one four-node adapter footprint; retained REES52 arm regulator | Replace electrical interface with two 691137710002 two-way blocks. Input: logical 1 VIN+, 2 VIN−. Output: logical 3 VOUT+, 4 VOUT−. Both input/output fuses remain 7.5 A provisional; arm module sustained planning ceiling remains below 5 A. Explicitly count TWO physical purchased blocks despite one MOD1 reference, or use two separately owned connector references with a verified graph translation. This does not establish regulator mounting holes or complete an on-board mechanical module assembly. |
| J6 | Molex 39-28-1023; protected 5 V USB hub output | Replace with 691137710002. Existing U9 nominal 6 A limit and 4.60 A allocation are below the 16 A catalog class; neither is a guaranteed instantaneous maximum. The 8 A converter sizing reserve is not a higher protected hub entitlement. Preserve U9/RSH4 and output polarity. |
| J1 | XT60PW-M battery input | Retain current battery connector and power/polarity qualification holds. |
| F1 | Phoenix external MIDI fuse-loop interface | Retain for the separate direct-fuse-holder task; never substitute the 16 A block into the provisional 30 A main path. Both existing F1 conductors are positive/raw and fused, not +/ground. |
| J3 | Molex 43650-0215; arm output | Retain this already-selected keyed family and distinct 7.5 V interface. A fixed block could carry its planning current, but changing it provides small board cost savings and discards the recorded drive/arm physical-family distinction. |
| J4 | XT30PW-M; Orin output | Retain this already low-cost separate connector in this pass. Do not confuse it with the arm: current J3 is arm and J4 is Orin. Replacing J4 by the same 5 mm block as J6 would add a similar-looking output with a different voltage; possible future change needs deliberately clear harness/marking. Existing XT30 exact-revision/contact-polarity mapping remains open. |
| J8/J10 | CONNFLY IDC 20/40 signal/power-control headers | Retain compact matched harness and all contact allocations. Screw terminals are a poor replacement for these numerous low-current signals. |
| J9 | Molex 39-30-1080; main and hardwired emergency coil-control loops | Retain keyed connector, distinct from low-voltage signal headers. Low coil current alone is not a reason to replace the deliberately segregated safety-panel harness. |
| J7/J11 | DNP optional interfaces, footprint unassigned | Do not populate or redesign while simplifying implemented power outputs. |

## Manufacturer and procurement evidence

- **691137710002**: [manufacturer datasheet](https://www.we-online.com/components/products/datasheet/691137710002.pdf), revision 001.003, 2021-07-30. Fixed horizontal wire entry; two poles, 5.00 mm pitch, 10 mm length; recommended 1.3 mm drilled holes. Published cULus current 16 A and VDE 24 A are condition-specific, not interchangeable guarantees for this board. Recommended screw torque 0.4 N m and strip length 6 mm. Manufacturer's conductor ranges and assembly instructions govern the chosen wire/ferrule. [element14 India 3767630](https://in.element14.com/wurth-elektronik/691137710002/tb-wire-to-brd-r-a-2way-12awg/dp/3767630), retrieved 2026-11-01: INR 37.46 qty1, minimum/multiple1; 12,494 UK stock, listed delivery 4–6 business days. Checkout/GST/freight not verified.
- **691218410002**: [manufacturer datasheet](https://www.we-online.com/components/products/datasheet/691218410002.pdf), revision 002.002, 2024-01-30. Fixed rising-cage horizontal wire entry; two poles, 7.62 mm pitch, 15.24 mm length, 12.5 mm depth, 21.5 mm height; recommended 1.6±0.1 mm drilled holes. Published cULus current 30 A; wire range 24–10 AWG, manufacturer metric range 0.2–4 mm². Use the manufacturer's full wire/preparation/torque instructions; EU tightening torque is 0.5 N m. [element14 India 3768507](https://in.element14.com/wurth-elektronik/691218410002/terminal-block-wtb-2way-24-10awg/dp/3768507), retrieved 2026-11-01: INR 164.00 qty1, minimum/multiple1; 304 UK stock, listed delivery 4–6 business days. Category search showed an older INR154.51; use the exact product page's 164.00 for this estimate. Checkout/GST/freight not verified.

A fixed terminal removes the separate plug/crimp assembly, but opening the wiring requires a screwdriver. Provide screwdriver access, correct torque, cable strain relief and wire bend clearance, especially near stacked boards. Terminate with power off. The 30 A J2 part is tall: its lower board width and removal of the plug do not imply a smaller height envelope.

Both maker datasheets specify contact resistance of 20 mΩ (2184 explicitly maximum). This is not a measured installed joint resistance or a thermal qualification. As a cautionary upper-bound calculation, two 20 mΩ poles at 15 A would dissipate 9 W total; therefore a catalog current number alone is not an acceptable board-temperature argument. At actual intended current verify clamped-wire/pad/copper losses and warm-enclosure temperature rise. Do not multiply current capability by solder-pad count. Fault clearing, wire ampacity and fuse/eFuse tolerances require a separate coordination check.

## Current-source checks

Reviewed exports:

- before-bom.csv SHA256 `958061C34FFB86FF96D5F39F6669317D9864A2C4F043A63D6CA65C168A3C507C`.
- before.net SHA256 `6225C6A7C5082F8FC6E3514654D3DBC223BBEFFE2F564156ECF96BFBB9196ED5`.
- Read-only exported-net parser: 223 components, 149 nets. Verified J2/J3/J4/J6 each logical pin1 positive and pin2 PACK_NEG; MOD1 1/2/3/4 = input+/input−/output+/output−. Verified F3 15 A, F4/F5 7.5 A, F6 10 A and F8 5 A values from export.
- Read current power budget, connector plan, 2026-10-31 cost/connector evidence and required AMR role/context/skills. Several older plan paragraphs still describe removed Orin boost/daughtercards and outdated connector families; they were not treated as live implementation evidence.
- No ERC/DRC, native mutation, physical test or drawing-created footprint verification by this reviewer. No harness validator needed for this report-only scope; contracts/skills/harnesses unchanged.

Planning board-component reduction for the three recommended substitutions is approximately INR682.35 using the previous Phoenix INR306.90/header allowance and J6 INR38.03 allowance: old J2+two MOD1+J6 = INR958.73; new J2+three small blocks = INR276.38. This comparison mixes a historical unavailable Phoenix allowance with current block listings; it is not a live delivered quote. Additional savings from eliminating three Phoenix cable mates plus the J6 crimp mate are not priced here. No F1 fuse/holder saving is claimed.

## Handoff to implementation owner

Preserve complete net membership and polarity; update both MPN fields, manufacturer, footprint, mate/assembly quantities, physical pin-map register and active notes. Remove obsolete Phoenix/mate claims from changed refs without rewriting historical evidence. Review fresh exported schematic pages and the actual new footprint pads, wire-entry orientation, tool access, installed courtyard and board pose. Keep main-fuse integration and REES52 exact mechanical mounting as separately visible pending work. Prototype qualification remains open after CAD transfer.

## Mechanical-drawing follow-up requested by coordinator

The coordinator extended this reviewer's write set to the two source PDFs; supporting original catalog and rendered first-page images were retained for auditable visual evidence. Manufacturer PDF endpoints returned HTTP403 when downloaded locally; web text remains available. Local PDF access was recovered through public mirrors without modifying native CAD.

| Local artifact | Provenance and version | SHA256 |
| --- | --- | --- |
| 691137710002.pdf | Manufacturer-authored revision001.002,2019-08-12, [distributor mirror](https://www.hkjdwchip.com/image/files/wrthelektronik-691137710002-datasheets-7762.pdf); older than current001.003webdatasheet. Page1 geometry visually inspected in691137710002.png. |07BDEF30DD2EE4A4693BEB44A719668F05D1BB178E5030C6AD9C8804A6167966|
| wurth-terminal-catalog.pdf | [DigiKey-hosted original manufacturer catalog](https://media.digikey.com/pdf/Data%20Sheets/Wurth%20Electronics%20PDFs/Terminal%20Blocks%20WR-TBL.pdf),09/2008; index19/printed14-20 mechanical view inspected in691218410002-catalog.png. |5DABCF6E922EF24A90ABE2D0555FE9CA9EBF892FCF2416A87F56705CD1B0A040|
| 691218410002.pdf | One-page extraction of the above historical catalog, NOT the current2024part datasheet. PDF title/subject explicitly identify historical source and current-rating limitation. |AE599D08CAD37DF823E2C0F7422CCC75ED8C852A69C5B098DBF19CAFC0A469B6|

Define local component/top-view coordinates with wire-entry front facing +Y, first project-numbered pole at(0,0), second at(+pitch,0). These are design polarity assignments for passive terminals; mark the resulting +/− functions on PCB/harness.

- **1377**: side view dimension3.5 is pinrow to wire-entry FRONT face. Body depth7.5 therefore gives back edgeY−4.0/front edgeY+3.5. Two-pole nominal bodyX−2.5..+7.5; pad centres(0,0)/(5,0). Height11.5; tails3.6; section0.7×1; recommendedhole1.3. The2.6/3front-view labels locate wire openings, not PCBpadcoordinates. Geometric magnitudes match the current001.003webextract. Reserve wire/screwdriver clearance beyond body/courtyard.
- **2184**: section drawing identifies4.6 as pinrow to REAR face. Depth12.5 therefore gives rearY−4.6/frontY+7.9. Nominal bodyX−3.81..+11.43; padcentres(0,0)/(7.62,0). Left modular tongue extends approximately0.6beyond nominal end; include Xmin−4.41in installed envelope/courtyard rather than clipping that tongue. Height21.5; tails4.2; section1×0.8; recommendedhole1.6±0.1. The catalog explicitly labels its PCBland view COMPONENT VIEW. These critical dimensions match the current002.002webextract; current2024picture itself was not locally rendered. Historical torque1.0Nmand5.3mm²range are superseded: use current2024manufacturerinstructions, not the old catalog table.

View/offset gate: historical drawings visually read and cross-checked against current manufacturer numeric extraction. Current full-datasheet image/version cross-comparison remains limited as described; no purchased-part geometry or mechanical fit inspection has occurred. Do not describe the historical extracted2184PDF as a downloadedcurrentdatasheet.
