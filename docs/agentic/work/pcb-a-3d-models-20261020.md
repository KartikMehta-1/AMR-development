# PCB-A 3D model update — recovery completed, remaining models pending

## Current accepted state after user-approved native recovery

User approved native recovery on a copy in the next turn. The clean backup was
copied into `PCB/_3d_models_20261020/recovery/AMR_Power_Safety_A/` with current
project dependencies. Current saved project was separately preserved under
`quarantine-current/`. Copied lock files were removed only in the unopened copy.
The canonical PCB editor was closed normally before recovery work.

Native footprint properties retained D7 at the freshly observed live pose
175.5,95 mm, 0 degrees. R90's model was added using native properties, not the
unsafe IPC writer. Native preview showed its terminals aligned to the two pads.
R90's original units metadata remains intact. Exact saved structural comparison
against the clean backup passes when excluding model associations and the
explicit D7 pose only: all 211 footprints and every other parsed node unchanged,
including pad/net IDs, properties, units and geometry. No J2 UUID changes retained.

Native board-only Save a Copy promoted this result to canonical. Exact local
destination and overwrite were inspected before confirmation. Canonical and copy
are byte-identical SHA256
`ea0f478842da280cbe42185459d1cc2fe4ca12738ca658a734fa5dbe76a82a62`.
No project or library files were promoted. Canonical project and PCB were
reopened natively. IPC confirmed exactly one open board at the canonical path,
R90 model readback matched, and saved hash stayed ea0f4788...76a82a62.
Remaining missing connector, relay, converter and capacitor
models are not claimed complete. Do not reuse set_placed_footprint_models for
writes until its footprint-unit preservation is fixed and independently qualified.

Manufacturer research identified exact TDK model URL for MOD2:
https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/3doutline_step/i1c_000_001.stp
The manufacturer table shares this between -000-R/-001-R. Not yet downloaded,
geometry-qualified or associated; distribution restrictions need respecting.

## Historical failed attempt below

2026-10-20. User authorized adding verified 3D models only.

## Current state

Do not continue model writes or treat this as an accepted design checkpoint.
The native model-only IPC operation on R90 added its model but removed its
`units/unit/name A/pins 1 2` metadata. Saved-file comparison detected this;
the remaining model batch was stopped. Pads/nets were not intentionally changed.

Verified original saved-board backup:
`PCB/_3d_models_20261020/before.kicad_pcb`, SHA256
`9f70c6906a63d69c990b53716a093a3d6cd22bcd0f275447109d936b8943477a`.
This backup predates unsaved editor changes and must NOT blindly replace them.

The first native save also persisted a pre-existing live D7 move from
175.57,95.375 to 175.57,91.5 and changed four J2 property UUIDs.
Native Ctrl-Z recovery did not target the model transaction: R90 still had its
model, while D7 changed to 175.5,95. That intermediate state was saved.
Ctrl-Y was then sent to reverse that recovery action. Its live result has not
been independently checked. The subsequent save was denied by auto-review
because the known metadata loss remained unresolved. No alternate save was tried.

## Prepared assets, not completed associations

Four installed KiCad 10 STEP files copied into the canonical project's
`3dmodels/`: R_0603_1608Metric, C_1210_3225Metric,
CP_Radial_D8.0mm_P3.50mm, CP_Radial_D10.0mm_P5.00mm.
Radial bodies are generic visualization models, not qualified supplier envelopes.
R90 alone has a model association; it is part of the rejected update.

## Next required action

Ask for authorization to recover through native KiCad on an isolated copy,
preserving the intended D7 placement. Do not overwrite the open board or repeat
the unsafe model IPC operation. Compare complete native structure, including
units, before accepting any repaired result. The read-only comparator is
`PCB/_3d_models_20261020/verify-model-only.cjs`; it correctly returned failure.
Other connectors, relay and converter models have not been added.
