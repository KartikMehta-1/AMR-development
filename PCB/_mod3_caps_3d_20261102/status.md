# PCB-A capacitor and model task — completed 2 November 2026

Both requested changes are **saved in the main PCB-A project**:
`PCB/AMR_Power_Safety_A/AMR_Power_Safety_A`.
No user placements were changed. The reviewed board SHA256 is
`15199ec1312b38078bfcd3aaf0b036889a048f5485b56691f9b61acdaa30ce55`.

## Capacitors

- Sheet09 and PCB retain C59/C60: two 22 uF/25 V Murata
  GRM32ER71E226KE15L, existing 1210 footprints.
- Removed C61/C62, their obsolete wires/junctions and board footprints.
- Kept input bulk/HF, bootstrap, feed-forward and soft-start capacitors, U9
  control/protection, shunt and all load allocations unchanged.
- Pair follows TI's 5 V/500 kHz reference: 44 uF nominal, approximately 35 uF
  typical effective at 5 V. The analytical ideal-capacitive ripple estimate is
  about 14.2 mVpp; ESR/ESL/layout and worst-case bias/temperature are excluded.
- Shifted R95 value text clear of C63. Fresh full-page and detail exports checked.

[Electrical selection and calculations](capacitors/implementation.md),
[source graph/ERC verification](capacitors/verification.json),
[native sheet export](capacitors/after.pdf).

## Models

Nine new clearly marked drawing-derived provisional assets cover 18 references:
J2/J3/J4/J6, MOD1, L5, F2-F9, J8/J10, MOD3 and U14. MOD1 uses two terminal
instances; every branch-fuse holder has an additional inserted-fuse model.
All 197 populated component footprints now have resolving model links. Only
TP1-TP20 and H1-H4 are intentionally bodyless. Existing assets are unchanged.
The native KiCad 3D viewer was inspected for gross origin/orientation/scale.

Exact supplier STEP download attempts were blocked/gated, so no downloaded
supplier-CAD success is claimed. Fuse seating/height is assumed; MOD1 depicts
terminals, not the external REES52 assembly; MOD3 is a body-only approximation.
Mating, cable/tool clearance, tolerance and physical fit are not qualified.
[Provenance](models/SOURCE_MANIFEST.md), [mapping and hashes](models/model-mapping.json),
[mesh validation](models/geometry-checks.json).

## Verified native transfer

1. Preserved a 62-file source/dependency backup and hashes. The task baseline
   includes the user's latest saved placements, not the older 1 November board.
2. Konnect applied schematic/library changes. A disposable model trial revealed
   that placed-model updates dropped KiCad unit/pin-group metadata.
3. Under the user's approved native working-copy exception, applied 18 model
   updates and the two capacitor removals to a copy. Native F8 repaired only
   those 18 unit maps. **Update footprint fields from symbols was OFF**;
   TP1-TP20 position exclusions therefore survived without a manual repair.
4. Saved/refilled candidate passed complete non-model native-tree comparison,
   221 retained poses/identities/attributes, all 605 logical source pin nets,
   model transforms/hashes/visibility, and unchanged project settings/zone rules.
5. Independent read-only review accepted it. Native Save a Copy promoted only
   the board. Canonical bytes equal the reviewed candidate; canonical model
   files and native readback independently passed too.

[Preview](native-unit-repair-preview.txt),
[canonical acceptance](canonical-verification.json),
[independent review](final-independent-review.md),
[DRC comparison](drc-comparison.json),
[62-file scope check](scope-verification.json).

Fresh DRC against the canonical project/library context is identical to the
reviewed working-copy report (`canonical-drc.json`). The main project was
reopened and its native 3D viewer inspected after promotion.

Root ERC: **0 errors, 0 warnings**. After refill DRC: **456 unconnected entries,
148 geometry/library warnings and 4 unchanged optional/DNP parity warnings**
(456 errors, 152 warnings overall). No new geometry/library finding. Fifteen
stale-fill clearance/hole/thermal errors disappeared; two deleted-capacitor
library warnings disappeared. Existing routing and silk/library issues remain.

## Checks run and next work

Konnect: root netlist export, root ERC, saved-board DRC, zone refill and save.
Python: `capacitors/verify_caps.py`, `models/verify_models.py`,
`verify_board.py <canonical-board> --output canonical-verification.json`,
and `compare_drc.py` all PASS. Native unchanged source/net/field and model
preservation checks are software/source evidence, not simulation or hardware.

Next: continue user-led component placement, place the compact MOD3 switching
loops according to TI layout guidance, resolve edge/silk/library differences,
then route and qualify currents, startup, transients, thermal and mechanical fit.
No hardware was powered, no purchase made and no fabrication outputs released.
