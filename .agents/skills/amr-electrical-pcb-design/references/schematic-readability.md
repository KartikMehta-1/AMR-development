# AMR schematic readability review

Applies to native KiCad schematics, not PCB trace routing or fabrication release.
The drawing should make circuit function, signal flow and actual connections
easy to follow without deciphering collisions or searching for paired labels.

## Two separate gates

- Electrical/source gate: component identity and values, pin mapping, polarity,
  exact net membership, hierarchy and ERC. Ratings/safety qualification is separate.
- Visual gate: inspect a fresh native export of the current saved source. Passing
  the first gate does not pass the second. Use PASS, FINDINGS or NOT VERIFIED for
  each gate; never claim overall review complete with known visual defects.

For a whole-project readability review or completion claim, inspect the root and
every child sheet. For a bounded redraw, inspect every changed page and affected
neighbouring content. Use full-page overview plus close views readable at the
intended paper size/normal working zoom. Render around 150-200 dpi, increasing
resolution or cropping when needed; tiny full-page thumbnails alone are not a
legibility check. Match reviewed output to the current source and record the
reviewed sheet/page set. Stale exports or unavailable rendering mean NOT VERIFIED.

## Acceptance checks

- No unintended text/text or text/symbol/pin/wire collisions. References, values,
  net names and pin numbers must be distinguishable and clearly associated with
  their own component or conductor. Check rotated and mirrored fields in the
  rendered page; coordinate changes alone do not establish correct placement.
- No clipping at sheet borders, note boxes or title blocks. Notes are readable,
  grouped by functional block and kept away from wiring. Avoid huge paragraphs
  covering circuits; preserve essential warnings and component-role explanations.
- Use consistent readable text sizes and spacing. Move fields, rearrange blocks
  or use a larger sheet before shrinking text to conceal an overflow. Shorten
  descriptive display text only when meaning and actual component value remain
  explicit; never silently change a part value/rating for presentation.
- Align components on the KiCad electrical grid. Give functional blocks breathing
  room and a consistent flow (usually source/input to protection/control to load).
  Place local series parts together: e.g. supply -> LED resistor -> LED -> return
  with a short visible wire, not separate same-name label islands when a local
  direct connection would be clearer. Do not add off-board parts to a board BOM
  merely to illustrate the remote circuit; use an explicitly marked note/detail.
- Route schematic wires with clear, mainly horizontal/vertical segments and few
  bends. Do not run conductors through unrelated symbols or text. Minimize
  unnecessary crossings, overlapping segments and long wires across other blocks.
  Junction dots must make joins clear; crossings without a join must remain
  unambiguous. No unexplained dangling segments. Labels are appropriate for
  distant blocks, common rails and hierarchy; retain them where they avoid clutter.
- Keep connector pin numbers, polarities, net names and off-board destinations
  easy to trace. Distinguish local labels, hierarchical ports, power domains,
  intentional no-connects and deferred/DNP interfaces. Physical-board ownership
  and current paths must not become ambiguous through a cosmetic rearrangement.

Intentional library graphics (such as pin text inside a symbol or a note inside
its own box) are not automatically defects. Assess whether anything is obscured
or misleading. Geometry/overlap tools may flag candidates, but neither their
absence nor approximate symbol bounding boxes proves visual quality.

## Findings, repairs and evidence

Record each defect with sheet/page, block and component references (or object
UUID when useful), what overlaps/is ambiguous, its impact and a concrete fix.
Use a close view when it materially helps locate the problem. An ambiguity that
can hide polarity or a safety connection outranks cosmetic spacing issues.

Review-only tasks remain read-only; pass findings to the authorized writer.
Repairs require the existing editor-closed/no-lock and verified-backup safeguards.
For presentation-only edits, preserve references, values, footprints, pin polarity
and all net memberships. Compare fresh before/after netlists and hierarchy,
rerun ERC, and re-render after the final repair; an intermediate image is not
final evidence. Explain any intended functional changes separately and obtain
the necessary design authority rather than calling them cosmetic.

The handoff states reviewed pages/output, open visual findings, electrical check
results and the next owner. Structural skill/harness checks validate instructions,
not actual reviewer behaviour or schematic readability.
