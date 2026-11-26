# Independent working-copy acceptance — 2 November 2026

**ACCEPTED for the bounded capacitor-removal/model-assignment migration.**
No actionable preservation or connectivity finding remains in the reviewed
saved working copy. This is not placement, routing, physical-fit or fabrication
approval. Reviewer performed no native or shared-document edits and no UI actions.

Reviewed board: `model-tool-trial/AMR_Power_Safety_A.kicad_pcb`.
Post-refill SHA256 independently checked:
`15199ec1312b38078bfcd3aaf0b036889a048f5485b56691f9b61acdaa30ce55`.
Earlier610bdfa7... checkpoint precedes native zone refill; it is not the final
candidate identity. Current `working-copy-verification.json` PASS matches the
post-refill candidate.

After approved native Save a Copy, independently confirmed that canonical
`PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb`
is byte-identical to this reviewed post-refill candidate, with the same SHA256.
All nine new model files in canonical `3dmodels/` also match their mapping
hashes. `canonical-verification.json` records PASS. Canonical persistence and
model dependency identity are therefore confirmed for this exact checkpoint.

## Independent checks against the original task baseline

Read `verify_board.py`, `native-unit-repair-preview.txt`, model mapping/source
manifest, model geometry report, original `board-before-snapshot.json`, actual
working-copy native board and final source netlist.

- **Inventory:**221 footprints; C61/C62 are the only deleted references.
- **Preservation:** compared the complete native tree of every retained
  footprint with baseline after removing only model nodes. All221 match
  exactly. Thus poses, copper/pads/drills, graphics/text, source paths, UUIDs,
  all unit maps, pin UUID maps, field contents/visibility, attributes and
  overrides are retained. This is stronger than checking coordinates alone.
- **Connectivity:** independently matched all605 logical pad-net pairs to
  `capacitors/after.net`; also checked that duplicate physical pads sharing
  a logical number have consistent nets. All match. C59/C60 retain the selected
  two-capacitor bank; no retained electrical connection changed.
- **TP policy:** TP1–TP20 retain `exclude_from_pos_files`. Full native equality
  also retains their BOM/DNP attributes, without relying on the F8 preview.
- **Native repair:** preview lists exactly18 unit-metadata repairs, the same
  18 model-target references. Its only errors are the known intentionally
  unassigned J7/J11/K2/RPRE1 footprints. Actual native readback, rather than
  preview wording, proves that the repaired unit maps equal baseline.
- **Root definitions:** board geometry/settings/zone rules, UUIDs, nets,
  keepouts and boundaries match after excluding only version/generator/net
  serialization nodes and recomputed zone fill caches. No definition change.
- **Model coverage:**197 modeled populated references. Only H1–H4 and
  TP1–TP20 remain intentionally bodyless. All unrelated models are unchanged.
  On all18 target references, independently resolved the attached new model
  paths, checked visibility and matched actual file SHA256 to each mapping
  entry. MOD1 has both block instances; F2–F9 each retain holder plus fuse.
  Parent's checker additionally verifies exact expected offsets, unit scales
  and zero rotations for these generated assets.

## Checker coverage and limits

The core checker correctly compares complete non-model native objects and full
source pad nets. Its model-list acceptance uses file basenames plus existence,
which alone could accept different bytes at another same-name path. This review
closed that gap by checking resolved asset hashes. Its logical pin dictionary
could hide inconsistent duplicate physical pad numbers if used alone; this
review checked each duplicate as well as the final map. Neither gap produced
a finding in the actual candidate.

The checker verifies the canonical project settings hash, not authority to
promote a copy's project configuration. Promote only the specifically reviewed
board/model/library changes; do not silently promote trial project settings.
Model paths must retain the same bytes and resolve in the canonical project
after promotion. The final canonical byte/model-hash readback above closes
this requirement for the reviewed checkpoint.

`after-drc.json` contains148 geometry/library warnings,456 unconnected items and
four known optional/DNP parity warnings. Compared with task baseline165
geometry findings/460 unconnected/four parity, the15 stale-fill clearance,
hole-clearance and starved-thermal errors are gone; the two removed-capacitor
library warnings are gone. No clearance/starved-thermal rule remains in this
saved report. Remaining baseline silk/text/library warnings and routing are
unfinished design work, not reasons to claim a clean manufacturing DRC.

All nine new assets are explicitly provisional drawing-derived visualization.
Fuse installed seating/height is assumed; MOD3 is body-only; connector clamp,
IDC mating/grid details, tolerances, cables and service access are not
qualified. Existing model geometry report validates finite meshes, bounds and
hashes, not physical fit. This reviewer did not independently re-dimension
every generated model from manufacturer drawings or inspect the final native
3D viewer. Native assembly visualization and physical-fit qualification remain
separate from this source/preservation acceptance; canonical bytes and asset
hashes were confirmed as stated above.
