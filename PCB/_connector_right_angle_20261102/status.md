# J8/J10 right-angle connector migration

Status: COMPLETE AND SAVED, 2 November 2026. Source/layout migration only;
physical harness and fabrication qualification remain open.

| Ref | Selected MPN | Saved footprint |
|---|---|---|
| J8 | CONNFLY DS1013-20RSIB-B-0 | AMR_CostMigration:Connfly_DS1013_20RSIB_B_0_ProjectGrid_Horizontal |
| J10 | CONNFLY DS1013-40RSIB-B-0 | AMR_CostMigration:Connfly_DS1013_40RSIB_B_0_ProjectGrid_Horizontal |

Canonical design is `../AMR_Power_Safety_A/AMR_Power_Safety_A/`.
The main board was promoted through native **Save a Copy** after isolated
verification. Saved main and reviewed candidate bytes are identical:
SHA256 `79e98ac9780cac128001069712f05c6b9ae210c8316c1a67823174298e22687f`.
Main project settings were not promoted or changed. Backup75files and their
hashes are retained in `backup/` and `baseline-hashes.json`.
The working-copy editors are closed. The canonical project and main PCB were
reopened in KiCad; Konnect confirmed the exact canonical document over IPC.

Canonical schematic fields, the visible readable Sheet07 note, new horizontal
footprints and provisional drawing-derived KEYTOP models are saved. J8 remains
20 contacts; J10 remains40. All60 complete pad records (including UUIDs, nets,
locations, sizes, drill and layers) are exact matches to the baseline. All221
component placements and footprint/unit identities are preserved. J8 anchor is
82.08,216mm and J10 is156,216mm, both180degrees. Mating is local-Y negative,
therefore global+Y/outward from the lower board edge. Body overhang6.94mm is
intentional; allow extra socket, cable, bend and service space.

## Verification

- Full before/after exported graph:221components,149nets, identical net
  membership. Only J8/J10 component records changed. Root ERC:0errors,0warnings.
- Main and working-copy preservation checker PASS; source/PCB FPIDs and custom
  fields agree, all retained poses/units/pad identities held, no project setting
  change. See `main-verification.json` and `working-copy-verification.json`.
- `07-after.pdf`, `07-after.png` and `07-note-after.png` inspected: full changed
  sheet and close-view note remain readable. Other pages were not redrawn.
- Native SVG layer export and top-down 3D render completed. New horizontal
  body models resolve; full model geometry is deliberately provisional.
- Native copper refill saved. DRC:455unconnected records,148design-rule
  warnings,4optional/DNP parity warnings. Exact-record comparison with baseline:
  zero additions;88stale zone-related geometry errors removed. Placement and
  routing are unfinished. See `before-drc.json`, `after-drc.json`, and
  [independent final review](final-review.md).
- Native F8 field syncing removed20test-point position exclusions during the
  isolated trial; all20 were restored and independently checked BEFORE main
  promotion. Default field syncing could not be replaced by Konnect's current
  field-only updater, which returned noop despite missing custom fields.
- Native undo regenerated114property UUIDs across28refs. Only direct property
  UUID children were excluded from semantic comparison. Every property value,
  text placement/visibility and all footprint/pad/unit identities remain checked.
  Reviewer verified6219globally unique UUIDs and no references to retired
  property UUIDs. This is disclosed metadata churn, not an all-UUIDs-held claim.

## Files and qualification limits

New model/library provenance: `models/SOURCE_MANIFEST.md`,
`models/model-mapping.json`, `models/geometry-checks.json`,
`models/photo-orientation-evidence.md`, `footprint-plan.json`, `contact-grid.csv`.
Updated BOM: `bom-after.csv`. Old vertical assets were retained unused.

The project-defined top-view numbering is intentionally preserved. Factory
contact/ribbon conductor numbering, mirrored mating views and every cable wire
need sample continuity verification. KEYTOP is supported by an exact20contact
photo, with40contact family inference; physical key, contact height, seating,
strain relief, cable current/drop and plugged-cable clearance remain HOLD.
The matched DS1016 socket family remains intended, not physically qualified.
No purchase, board energizing, firmware change or manufacturing release occurred.

## Executed check commands and outcomes

- `python PCB/_connector_right_angle_20261102/verify_migration.py --board
  PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb
  --output PCB/_connector_right_angle_20261102/main-verification.json`: PASS.
  Same check on the working copy: PASS. Runtime used was the bundled Python.
- Konnect root netlist/ERC, schematic PDF, board SVG, top-down 3D render, BOM,
  IPC zone refill and saved-file DRC exports: completed. Reports above preserve
  findings and distinguish baseline issues from additions.
- `python agent_harness/software/validate_context_memory.py`: FAIL because the
  repository's older source snapshot differs across many existing workstreams.
  This is a context-freshness failure, not a connector/netlist failure. Relevant
  role/task sources were freshly read; no snapshot hashes were blindly rebased.
- No simulation, hardware check, firmware flash, electrical load test or
  manufacturing release was performed.
