# PCB-A layout-readiness work packet

Date: 2026-10-08
Authority: Kartik requested progress as far as possible on PCB_A_NEXT_PHASE_PLAN.md.
Mode: source implementation, bounded design research and source-only verification.

## Assignment and write ownership

- Primary: root-only presentation redraw, generated component/interface inventory,
  issue register, layout constraints, plan/build-log/project-tracker integration.
- Electrical specialist (ordinary subagent, role-file fallback): only
  `PCB/PCB_A_PART_SELECTION_REVIEW.md`; research actual parts and qualification
  gaps. No native edits or shared-file writes.
- Independent safety specialist: read-only cross-board/current-path review.
- Independent readability reviewer: read-only final root review and source checks.

Primary native write set: root
`PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch`
only for presentation. Any later functional substitution requires separate
evidence and a recorded intended net/component change; do not hide it as cleanup.

## Baseline and safeguards

All 14 native files backed up and SHA256-compared at
`PCB/_layout_ready_20261008/baseline/`. Native schematic/PCB editors absent and
no project lock at backup. Fresh `before.xml`, `before.pdf`, `before-erc.json`:
ERC zero. Current child circuits retain approved UI motion permission,
hardwired actuator emergency cut and automatic power restoration semantics.

Root redraw may enlarge the paper and move sheet boxes/ports while retaining
their identities, types and files. Replace long crossing hierarchy wires with
short regular-labelled stubs; labels are for distant blocks, not replacements
for useful local circuit wiring. Compare full-root component and named-net pin
membership exactly before/after. All child/non-root native bytes must remain
identical. Export final PDF/ERC and inspect root overview plus readable crops.

## Acceptance and stop conditions

- One canonical inventory tied to the saved native source; separate physical
  part counts from conceptual coil/contact, DNP and test-point symbols.
- Prioritized issues with owners, evidence, smallest next action and explicit
  layout/routing/release gates. No provisional number promoted to a qualified rating.
- Part candidates linked to current primary documentation, not purchase approvals.
- No frozen board outline/footprints/routing for unidentified modules, relays,
  interface endpoints or unknown mechanical envelope.
- No native write while editor/lock is active; recheck before applying patch.
- No hardware, firmware implementation/flash, CAD mutation, purchases,
  manufacturing release, commits or policy/personal-memory maintenance.

Context validator reports stale shared snapshots. Relevant live sources are
inspected; do not blindly refresh snapshot hashes to suppress the warning.

## Continuation result — 2026-10-09

- Root native redraw applied only after complete isolated candidate netlist/ERC
  comparison and independent visual PASS. One atomic patch, not intermediate
  wire deletion. Fresh 14-file backup at `before-apply-20261009/`; editor/lock
  guards PASS. Applied root exactly preserves 195 components / 135 named nets,
  hierarchy, original notes and all non-root baseline bytes; ERC 0/0.
- Scope exception recorded: Sheet 06 D10's wrong 40 V caption corrected to
  manufacturer-rated 30 V, not a part substitution. Final checker allows only
  this exact text change; all nets and other component properties preserved.
  Final root/Sheet 06 source-associated bounded visual gates PASS. Prior child
  review evidence is retained; no new independent all-page approval claimed.
- Final-source inventory, prioritized layout issue register, part-selection
  review and preliminary placement constraints saved. Standalone U9 exact
  footprint prepared by specialist, unassigned and provisional; independent
  drawing/body-dimension resolution and fabricator/assembly acceptance open.
- Shared plan/build log/project tracker and U9 passive pin descriptions aligned.
  Parts/endpoint/packaging qualification prevents physical layout freeze.
- KiCad CLI full-root netlist/PDF export PASS; ERC PASS with zero findings;
  `verify_readiness.py applied-root` and `verify_readiness.py final` PASS.
  `prepare_root.py inventory final.xml` PASS. Context snapshot validator FAIL
  due to known stale snapshots; live sources read, no blind refresh.
- Source-only harness validation (16 scenarios), static contract checks and
  helper Python syntax PASS. Primary independently checked U9 maker drawings
  and loaded/asserted twelve exact pad centres/sizes; source candidate PASS,
  body-dimension/process/CAM/placed-board gates remain open and unassigned.
- No robot runtime, hardware test, purchases, policy/personal-memory changes,
  firmware implementation, physical placement/routing or fabrication release.

Full commands/evidence and bounded review detail are recorded in
`PCB/_layout_ready_20261008/README.md` and the PCB build log.
