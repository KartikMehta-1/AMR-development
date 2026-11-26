# Minimum placement-only refinement

2026-10-17. Proposal revision2, not applied by this worker. The primary's initial seven-part copy placement preserved inventory and score but added three native silkscreen warnings, recorded in `../copy-after-drc.json`. This refinement keeps the same seven-reference allowlist and changes only three poses; all values, identities, nets, local geometry and field offsets are preserved.

| Ref | Final x mm | Final y mm | Final angle | Change from first copy trial |
| --- | ---: | ---: | ---: | --- |
| C12 | 144 | 159.5 | 180 | Move up2mm |
| C13 | 137.4 | 168.8 | 180 | Move up1mm |
| C15 | 117.4 | 179.5 | 90 | Move up5.25mm and rotate180deg from its original270deg |

U3 remains `(145,177,0)`; D10 `(131.5,175.3,90)`; L4 `(126.5,184.75,180)`; C14 `(113.4,184.75,180)`. All remain F.Cu. Updated full allowlist: [electrical-pilot-proposal.json](electrical-pilot-proposal.json).

The repeated nominal courtyard screen compared each of seven pilot envelopes with all other210 footprints:1470 ordered comparisons, zero overlaps, same0.45mm minimum U3/D10 gap. The closest held references are TP14/TP19,3.875mm from C12. Revised pilot envelope is x107.4..151.45/y153..191.65, inside the proven `(20,20)` to `(260,200)` outline. No native or held footprint was moved by this worker.

Actual reference glyph strokes came from the F.SilkS groups in `../copy-pilot-front.svg`, not nominal font dimensions. After the proposed translations:

- C13 glyph ymax171.8598 clears U3 pin1 triangle ymin172.32 by0.4602mm before stroke expansion. It avoids the original C13/U3 overlap.
- C12 glyph ymax168.0798 versus U3 glyph ymin169.1798 gives1.10mm centerline separation, approximately0.95mm after both0.15mm text-stroke halves.
- C15's rotated/transformed glyph envelope is x114.3402..115.3402/y178.2381..180.7619. Its minimum centerline distance to the C14 silkscreen circle is0.783604mm, approximately0.648604mm after text/ring stroke halves. The label also lies outside the installed D8 capacitor body. At the original y184.75 with only90deg rotation, the label would lie inside C14's body, so that apparently simpler change was rejected even though it might clear native DRC.

C15 positive pad1 becomes `(117.4,180.45)`, ground pad2 `(117.4,178.55)`. Its pad1-to-L4.2 proximity is5.576065mm, a modest increase from3.674915mm to retain an exposed label. C13 input pad1-to-U3.1 becomes4.903060mm; C12.1-to-U3.1 becomes15.589500mm. Switching-node geometry and its previous5.85mm diode/10.834782mm inductor pad-center proxies are unchanged. These are geometric distances, not routed lengths or loop qualification.

Checks used read-only PowerShell `Get-Content -Raw | ConvertFrom-Json` and SVG XML parsing with explicit rigid transforms. Source geometry is the matching reopened baseline plus the primary's moved-copy SVG. The updated JSON was written only after the nominal courtyard/glyph/body screens. No native DRC or visual approval of this revision is claimed; the primary will apply only these three copy changes and immediately run native DRC/readback/render. The first trial's three new warnings must disappear with no new geometry, silk or connectivity finding before canonical consideration.

No final placement freeze, routing, rules/library/tool repair, thermal/stability/current qualification, manufacturing or hardware action is authorized by this proposal. The original floorplan/qualification holds remain open.
