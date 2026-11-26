# F1 mounting — bounded carrier-first handoff

2026-10-10. Read-only native/shared-source investigation; only this report and audit assets written. No purchase, energizing, runtime or fabrication approval.

Later coordinator integration supersedes the189-footprint/missing-F1 checkpoint
in the research below: the positive-only external-holder interface is now explicit
in the saved schematic and190-footprint/600-pad native board. See
[current layout progress](../PCB_A_LAYOUT_PROGRESS.md). Holder/harness/coding,
guarded raw path and hot-current qualification remain open. Earlier source counts
and the request to choose an interface are historical research, not current status.

## Practical selection

Select **Littelfuse 04980900ZXT as the external mechanically supported holder candidate** for provisional F1 **0498030.M, 30 A MIDI**. It includes M5 terminal hardware and a protective cover. Do not substitute miniature blade holders, solder the fuse tabs directly, or treat ordinary PCB screw holes as a current-qualified bolted contact.

**No defensible, drop-in soldered PCB MIDI holder was established in this bounded pass.** A direct PCB REDCUBE stud option was rejected for incompatible tightening torque. Existing 189-footprint placement progress need not stop: retain an explicit external-F1 interface hold, or adopt the proposed two-wire interface below as a coordinator-owned source design change. Neither option qualifies 30 A continuous operation.

## Current source and net identity

Read current `PCB_A_COMPONENT_CLOSURE.md`, `PCB_A_PHYSICAL_PIN_MAPS.md`, `PCB_A_LAYOUT_ISSUE_REGISTER.md` and `_physical_closure_20261010/after.xml`. The issue register A02/A12 still requires F1 mounting and high-current/thermal qualification. Current source packet records194 components /137 nets /189 footprints. Blank references are F1 and intentional DNP J11/J7/K2/RPRE1; F1 is not DNP.

Exact logical interface in current `after.xml`:

- F1.1 = `/Pack Entry/PACK_RAW_POS`, shared only with J1.1 (lines5534–5536).
- F1.2 = `/Pack Entry/PACK_FUSED_POS`, shared with D2.1/F2.1/K1.30/K2.1 (lines5527–5532).
- F1 part field is0498030.M and mounting remains unresolved (lines289–307).

Omitting F1 from the PCB does not implement this connection. Do not mark it DNP, short these nets, or silently place the fuse upstream of J1 and call that net-faithful.

## Manufacturer facts, not system qualification

[Current Littelfuse holder datasheet](https://www.littelfuse.com/assetdocs/midi-498-datasheet?assetguid=5a3ddf39-419e-44c6-91bf-270e6a6d560b),012826-A,2026:04980900ZXT is the **in-board mounting-base style**, bolt down through M3 mounting holes, with washers/hex nuts and A/D cover. “In-board” describes mechanical mounting position; it does **not** mean solder terminals. M5 fuse studs are separate from the mounting holes. Maker lists150 A continuous /200 A maximum /58 VDC for the holder family; these are catalog references, not the AMR contact/harness/temperature rating. Fuse is separate.

[Selected fuse maker datasheet](https://www.littelfuse.com/assetdocs/midi-32v-bolt-down-series-data-sheet?assetguid=b55e8034-180d-40f6-a0a7-bebc2d4a94f5),07/01/2024: `.M` selects black housing, **two M5 holes**. Nominal fuse hole-center spacing30 mm, holes5.5 mm, overall41x12 mm;30 A outline8.0 mm high with0.41 mm terminal thickness. M5 mounting torque4.5 +/-1 N·m. These fuse holes are not a PCB land recommendation. The30 A row is not UL-recognized; do not borrow recognition from40–100 A. Maker typical derating gives28 A at20 C and24 A at65 C;30 A element identity is not approval for30 A continuous enclosed operation.

## Exact holder drawing inspection

[Manufacturer drawing mirrored by Waytek](https://assets-fe147638ed.cdn.insitecloud.net/cd0c8b3f79dce38/46008_a.PDF), downloaded as `f1-holder-04980900ZXT-drawing.pdf`; raster-only original, visually inspected using `f1-holder-drawing-1.png`.

Title **MIDI FUSE HOLDER**, drawing number **04980900ZXT THRU 04980915ZXT**, revision **B**; initial drawing05/25/05, revision06/07/07. Part table identifies04980900ZXT as **STYLE1**, cover openingsA/D, no fuse included, split washer/hex nut included. This legacy exact drawing must be reconciled with current delivered revision before a final mechanical freeze.

Style1 mounting pattern, top view shown without cover/hardware:

- Two **3.81 mm diameter** mechanical holes, diagonally staggered.
- Hole-center X separation40.59–41.19 mm; Y separation14.94–15.54 mm. Midpoint dimensions40.89/15.24 are derived nominal values, not tighter tolerances.
- Right hole is lower than left in the drawing. With left-hole datum and KiCad down-positive Y, nominal second mechanical center would be(40.89,15.24) mm. These are **nonconducting holder mounting holes**, not F1 electrical pads.
- Drawing note specifies **4.0–5.0 N·m** for MIDI fuse-terminal/connector locking nuts. That interval lies within the selected fuse's3.5–5.5 N·m range, but current holder installation instructions, lug stack and tool/process still require review before torque is issued as an AMR assembly instruction.
- Stud/contact land diameter, ring-lug stack thickness limits and full Style1 body datum were not established here. No fabricated electrical pad or complete footprint was generated.

Do not use Style2 tab geometry from04980903ZXT/04980923ZXT for Style1. The latter two have M6 **mounting tabs**, not M6 fuse terminals.

## Rejected direct PCB stud path

[Würth786203075 primary datasheet](https://www.we-online.com/components/products/datasheet/786203075.pdf),revision001.003,2024-09-26, saved `f1-rejected-redcube.pdf`: M5 external-thread REDCUBE press-fit, maximum tightening torque **2.2 N·m**. Selected fuse minimum is **3.5 N·m**. The allowed intervals do not overlap: **reject direct fuse clamping to these studs** without maker-approved redesign. Its130 A at20 C catalog reference cannot override that mechanical incompatibility.

Press-fit also requires controlled plated-hole construction,1.6–2.7 mm PCB thickness, supported insertion and no subsequent soldering/rework; not an ordinary soldered-stud shortcut. Two such terminals could potentially connect separately torqued cable lugs to a remote holder, but that is a new PCB/process/contact qualification task, not closed by the fuse drawing. No press-fit candidate footprint is proposed now.

## Net-faithful external-holder interface proposal

Least new package work: reuse the already-inspected **Phoenix1720796 PC5/2-GF-7.62 six-leg / two-potential header**, with1777833 screw-flange mate and a supported short two-wire harness to the external holder. The existing connector packet resolves its pad grouping and drawing; do not reuse a generic two-pad connector.

For coordinator consideration, an F1 **external-holder interface footprint**, explicitly labelled as such, could preserve logical pins:

| PCB logical node | Physical path |
| --- | --- |
| 1, PACK_RAW_POS | Header potential1 → coded harness conductor → holder input M5 joint |
| 2, PACK_FUSED_POS | Holder output M5 joint → coded harness return conductor → header potential2 |

Both conductors are **positive**, raw/fused, not +/GND. This is not the fuse holder mounted electrically on PCB-A. Count the external fuse, holder, mating plug, lugs, fasteners and harness separately in assembly inventory. A source field retaining only “Littelfuse0498030.M” while assigning a Phoenix footprint would be misleading unless the interface ownership is explicitly represented.

The32 A nominal Phoenix catalog reference gives a plausible provisional30 A interface, **not hot30 A approval**. Verify connector/cable/lug derating and joint losses. Place the interface near J1 and mechanically support the external holder and cables; assess exposed raw-positive pins, strain, cover access and short protection. The unfused path J1→PCB raw node→outgoing holder conductor must be minimal and protected mechanically; placing a main fuse close to the battery is preferable where architecture permits, but moving it upstream of J1 is a separately reviewed topology/harness change. Do not erase the current raw/fused distinction.

## India procurement screen — observations only

[element14 India04980900ZXT,order2762077](https://in.element14.com/littelfuse/04980900zxt/fuse-holder-200a-32v-bolt-down/dp/2762077), opened10Oct:2005 UK-stock units,4–6 business-day listing,MOQ1/multiple1,Rs1,253.35. Exact holder includes hardware/cover; fuse not included. This is a low-risk sourced mechanical boundary, not a guarantee of arrival or current rating. No purchase.

[Mouser India04980900ZXT](https://www.mouser.in/en/ProductDetail/Littelfuse/04980900ZXT?qs=Ou0eh4mBcOzgGQl3vuzd%2FQ%3D%3D) indexed listing:2068 stock,MOQ1,Rs1,148.91. Exact page was not freshly opened successfully; use as alternate supplier lead, not guaranteed live stock. Cheaper04980923ZXT listings omit hardware and use different mounting tabs; not a like-for-like low-cost substitute. No exact sourced soldered MIDI PCB holder found in the bounded search.

## Next handoff and remaining evidence

Primary chooses whether to retain F1 missing-footprint hold or implement the explicit two-wire external-holder interface; no native changes by this specialist. Continue unrelated placement now. Before F1 critical-path routing/freeze: current holder drawing/installation revision, lug MPN/crimp process/stack/clearance, cover/cable bend envelope, connector hot-current and trace/busbar sizing, PCB mechanical support, battery prospective fault current and fuse/harness coordination.30 A remains provisional. Supervised physical torque/thermal/fault checks require separate authority.

Checks: current docs/netlist and saved-board records read; holder drawing download/render/visual inspection PASS; REDCUBE primary download/read PASS; primary holder/fuse endpoint curl403 and two distributor PDF downloads timed out at25 s. Web reader nevertheless exposed current primary holder/fuse specifications. No simulated/hardware validation or native pad integration.

Asset SHA256:

- `f1-holder-04980900ZXT-drawing.pdf`: ABD94334010332430F216A360F5C290BB5E4E0AE57A3525B2E8E354E3F291E74
- `f1-rejected-redcube.pdf`:136C85D75E2DF25B68EDB4A119FD8F54B77B471FFC1AD4883E35504670E2F333

Native190-footprint completeness, fabrication readiness and actual30 A operation are **not** claimed.
