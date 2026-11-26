# Economical connector review — 2026-10-31

## Subsequent implemented decision

The coordinator accepted an explicit **project-defined** contact grid and new
matched harness for CONNFLY DS1013 J8/J10. Both substitutions are now applied
in the canonical schematic; native readback and `idc-graph-review.json` retain
all logical nets and symbol identities. See `J8-J10-project-contact-grid.csv`
and the canonical [pin-map register](../PCB_A_PHYSICAL_PIN_MAPS.md).
The initial review below predates that decision and is historical for IDC.
No manufacturer pin1 or drop-in Molex compatibility is claimed. AMASS power
polarity/revision remains open; existing power connectors are retained.

Scope: read-only source/geometry review. Sole KiCad writer is `cost_finish`.
Only this report was written. No connector, pin, net, footprint or harness
assignment changed. Current J8/J10 remain Molex90130-1120/-1140 in MCP readback.

## Result and immediate handoff

**Do not block converter/fuse migration on these connectors.** The economical
connector families are credible, but the exact manufacturer-to-physical-contact
mapping is not completely accepted from the present evidence. Retain current
native connector assignments until the narrow remaining mapping checks close.

No manufacturer is required to use the project's arbitrary pad numbers for
AMASS power contacts. Once the physical positive terminal and corresponding
solder tail are correlated in an identified view, the project can define pad1
as positive and pad2 as return. The missing evidence is that physical
correlation for the selected female/male PW revisions, not a numbered-pin table.

## AMASS evidence actually inspected

- Saved manufacturer catalog `evidence/amass-catalog.pdf`: printed page15 /
  index14 XT60PW; printed page8 / index7 XT30PW, rendered directly at3x for
  inspection. Exact PW family and M20/M30/F20/F30 leg suffixes are visible.
- Saved XT60PW-F V1.2 drawing `amass-xt60pw-0.png`: two7.2mm-pitch power
  holes, two13.5mm-spaced retention slots and body profile. No unambiguous
  positive/negative annotation is shown on that drawing.
- Official AMASS four newer dimension/PCB-land PNGs, including coordinator's
  `amass-official-1731552551111812.png`: body/leg geometry, including updated
  2x2.9mm power holes and0.8x1.9mm retention slots. These differ from the older
  V1.2 recommendation; do not combine old/new dimensions into a qualified land.
- Coordinator-fetched official photograph
  `amass-official-240409143111425.webp` was visually inspected. It shows the
  **XT60PW-M** with a molded plus-like mark on the exposed left side in the
  oblique mating-face photograph. This is useful supporting evidence but does
  not show both solder tails or the selected female variant. It does not alone
  qualify the XT60PW-F or XT30PW-F/M pad mapping.

[Official XT60PW family page](https://www.china-amass.com/biao/289.html),
[official inspected photograph](https://www.china-amass.com/public/upload/20240409/240409143111425.webp),
[official newer PCB land](https://www.china-amass.com/ueditor/php/upload/image/20241114/1731552551111812.png).

The current official XT60PW web page states35A maximum at85K temperature rise
and80VDC, while the old V1.2 sheet states45A/500V. The catalog also has different
rating presentation. Treat the exact bought suffix/revision as its own evidence;
do not use the most favorable rating from different generations. None of these
catalog maximums establishes our warm-board continuous ampacity or hot-plug duty.

The next useful input is one exact controlled drawing or manufacturer photograph
showing the selected PW contact polarity and both solder tails/key simultaneously,
or a purchased-part continuity check before fabrication. More generic XT-family
searches and repeating already-inspected mechanical PDFs will not close it.

## CONNFLY DS1013 / DS1016

The earlier note saying the DS1013 PDF was unavailable is superseded: the saved
manufacturer PDF `evidence/connfly-ds1013.pdf` was inspected through both PNGs.
Page1 is the applicable THT V/T family, drawing C-DS1013-XXXX-X-X-G, RevG2018;
page2 is SMT and is not applicable to the proposed THT part.

| Proposed board part | Maker-proven geometry/ordering |
|---|---|
| DS1013-20SSIB1-B-0 |20contacts, straight V/T,33.00x9.10mm body,22.86mm end-contact span,2.54mm column/row pitch,0.64mm square contacts,1.02mm recommended finished holes,3.10mm solder legs |
| DS1013-40SSIB1-B-0 |40contacts, straight V/T,58.40x9.10mm body,48.26mm end-contact span; same pitch/contact/hole/leg geometry |

Maker top/section drawings show the central polarizing key opening and body
shape. They **do not show numbered contacts or a molded pin1 marker**. The
series photograph is expressly reference-only and combines variants. Therefore
do not describe a library's square pad or generic IDC odd/even convention as
manufacturer-proven physical pin1. Existing Molex CA4 mapping is also not proof
of the CONNFLY orientation.

One permissible future path is an explicit project-defined contact grid for
both ends, referenced to the key opening and component-top view, with a matching
custom footprint and ribbon assembly drawing. It must preserve J8/J10's present
logical net allocations and verify actual IDC socket wire-entry/mating mirror
and stripe position. This would be a **new harness contract**, not a drop-in
cross-reference; it has not been implemented or accepted in this bounded review.

Proposed socket mates are DS1016-20MA2BB / DS1016-40MA2BB; the saved DS1016
drawing establishes the family and strain-relief/polarization choices. Actual
wire-to-cavity assignment, locking/strain relief, current per contact, cable
drop and no-hot-plug qualification remain open. A cheap header price alone is
not a complete qualified cable assembly.

[Manufacturer DS1013 drawing](https://en.connfly.com/static/upload/file/pdf/DS1013.pdf),
[manufacturer DS1016 drawing](https://en.connfly.com/static/upload/file/pdf/DS1016.pdf),
[manufacturer DS1013 product page](https://en.connfly.com/list_76/130.html).

## Checks and limitations

- MCP `get_schematic_component` readback confirmed current J8/J10 exact library
  IDs, MPNs, odd/even symbols, UUIDs and current held assembly notes.
- Visually inspected saved maker drawings/catalog and newly fetched official
  male photograph/land, rather than assuming linked files were proof.
- `python agent_harness/software/validate_context_memory.py`: FAIL because listed
  sources changed. Re-read current relevant role/skill/context/connector/pin
  sources; no stale hashes were rewritten. This is unrelated to ERC or DRC.
- Git status contains extensive pre-existing changes, preserved. No CAD/native
  mutation, procurement, hardware action or manufacturing release performed.
