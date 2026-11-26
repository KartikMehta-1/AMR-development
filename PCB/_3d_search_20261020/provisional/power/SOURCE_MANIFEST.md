# Original provisional power models — 2026-10-20

User-approved fallback: original dimensioned visualization models for MOD2,
RSH1 and L4. This worker's only write set is this new folder. No KiCad source,
board, library, project setting, model association or native UI changed.
The restricted downloaded L500F STEP was neither read nor reused for generation.

These amber models are **PROVISIONAL**, not manufacturer CAD, tolerance
envelopes, approved physical mates, clearance qualification or fabrication data.
Only drawing dimensions listed below are implemented/checked; simplified
features and unresolved registration remain disclosed.

## Actual model files

| Ref | File | Bytes | SHA256 |
| --- | --- | ---: | --- |
| MOD2 | `PROVISIONAL_MOD2_TDK_i1C2W010A120V-001-R_STANDARD3p68.wrl` | 27908 | `27F44C71AB5373CA472EC0C7159B2B5FD78D87BE19F5CA0D18FCBBDFBE6A5912` |
| RSH1 | `PROVISIONAL_RSH1_Bourns_CSS4J-4026R-1L00F_HMAX2p70.wrl` | 4677 | `74DDAAF64C9B6155D2F41CEEC1581F97A772A1B9A94E01E93C04A06AD4647916` |
| L4 | `PROVISIONAL_L4_Bourns_SRP1265A-330M_LEADFRAME.wrl` | 3412 | `6F18A0FA20C3DDE1D4B4BE0FD9C067C222B4017CB409644246BF4E96B219056E` |

Original source generator: `generate_power_models.py`. Saved asset inventory
and exact bounds: `GENERATED_ASSETS.json`. Independent emitted-file parser and
dimension/mesh checks: `verify_power_models.py`, results `VERIFICATION.json`.
`PROVISIONAL_POWER_PREVIEW.png` is an offline polygon preview, not a KiCad
renderer or native fit check.

## Manufacturer drawing sources and exact provenance

| Source | Drawing used | Local SHA256 |
| --- | --- | --- |
| TDK i1C manufacturer specification, user-supplied retained original `PCB/_converter_closure_20261012/i1c-user-supplied-spec.pdf`; [manufacturer specification URL](https://product.tdk.com/system/files/dam/doc/product/power/switching-power/dc-dc-converter/specification/i1c_spec.pdf) | June8,2026 rev6 p1 standard3.68mm pins, p2 optiontable (-001 standard0.145inch), p4 mechanical/top-view hole pattern | `18597EFAFAF3754A0D6F5DE6B0CDD84CC4BEA05E5FAC6A403474EA615A56046D` |
| Bourns `PCB/_design_completion_20261010/CSS4J-4026.pdf`; [manufacturer datasheet](https://www.bourns.com/docs/product-datasheets/css4j-4026.pdf) | Rev01/26 p2 product dimensions, 1L00 Hmax2.70mm, recommended pad layout | `27BE7941FF95AFC1C0A98AC573D33A987279CE2EE55985ED78308D502543E49D` |
| Bourns `PCB/_design_completion_20261010/SRP1265A.pdf`; [manufacturer datasheet](https://www.bourns.com/docs/Product-Datasheets/SRP1265A.pdf) | p1 explicitly maps330M to Lead Frame Terminal; body and terminal dimensions | `30B470999B737A6350CE5B09A917A5F12090C2E0895A78DDC15285E3D44EC649` |

Drawing pages were rendered with Poppler and visually inspected. The retained
`tdk_mechanical_p4.png`, `css4j_dimensions_p2.png`, `srp_dimensions_p1.png`
are manufacturer drawing evidence only; their underlying copyrights remain
with their owners. Generated models use original simple mesh construction
from dimensional facts; no manufacturer model geometry, logos or markings copied.
No legal conclusion about patents/trademarks/design rights is implied.

An older similarly named `PCB/_physical_closure_20261010/i1c_spec-mouser.pdf`
failed PDF decoding because its bytes are HTML. It was **not** used. The valid
39-page user-supplied manufacturer rev6 document above controls MOD2 geometry.

## Coordinate, origin and unit contract

All models use the requested KiCad association contract: scale1, rotation0,
offset0. **No association has yet been applied or accepted.** Model X equals
footprint-local X; model Y equals negative footprint-local Y; Z is up.
Construction geometry is dimensioned in millimetres; **all emitted
IndexedFaceSet vertices are pre-divided by2.54**. No Transform node exists.
The only container is a plain Group. KiCad's WRL2.54mm/unit decoding factor
therefore recovers the listed millimetre dimensions with association scale1.
Conversion is already baked into each vertex; do not add model scaling.

All bodies use diffuse amber`0.95,0.52,0.10`; contacts are grey. Every file's
header/WorldInfo explicitly identifies original provisional visualization.

### MOD2 selected I1C2W010A120V-001-R

- Origin is raw pin3 at(0,0,0), same as current saved footprint
  `Orin_Candidates:TDK_i1C_6Pin_TOP_rev6_DRAFT`.
- Case envelope26.42x26.42x10.20mm, footprint-local edges[-3.00,23.42]
  in bothX/Y; modelY[-23.42,3.00]. Body bottom is assumed PCB topZ0.
  The maker's recommended pattern gives3.0mm pin-to-body offset; opposite
  edge difference3.10mm follows26.42minus20.32minus3.00, matching local draft.
- All six cylindrical pins diameter1.02mm,32 facets, Z[-3.68,0]. Standard
  3.68mm pins are selected by the -001 option; **5.59mm long-pin options are
  excluded**. Nominal pin-length rounding follows the maker's3.68mm dimension.
- Footprint coordinates from MCP:1(0,12.70),2(0,7.62),3(0,0),4(20.32,0),
  5(20.32,10.16),6(20.32,20.32), allmm. ModelY values are their negatives.
- Simplifications: solid amber case, no underside inset/potting/metal seam,
  reliefs, labels, solder or bends. No unidentified standoff invented.
  The model does not qualify body seating, finished-hole fit or actual tolerances.

### RSH1 selected CSS4J-4026R-1L00F

- Uses selected1L00 Hmax2.70mm; **not L500's3.04mm**. Overall generated
  bounds10.06x6.60x2.70mm. This is a mixed nominal XY/max-height visualization,
  not a full maximum-tolerance envelope.
- Datum follows current F.Fab rectangle: footprintX[-5.03,5.03],
  footprintY[-3.80,2.80], so modelY[-2.80,3.80],Z0 at seating plane.
- Original simple U-bridge **body/force-envelope** approximation with elevated
  amber plate and two grey side riser envelopes. Force envelopes use
  nominal2.00x4.70mm and strip thickness0.43mm. Sense terminals are omitted.
  Corner bends, trimming area,
  engraving, alloy transitions and local reliefs are omitted.
- **Sense-terminal model OMITTED pending current draft land registration review.**
  The current local draft's separate copper sense pads are at
  footprint(±4.025,-4.05),size2.55x0.90. The initial provisional sense feet
  overlapped these copper pads by only0.20mm inY; they were removed before
  association rather than moved to suggest fit. The current WRL has **no
  sense feet**, and its WorldInfo explicitly records the omission. This is a
  separate electrical-library registration issue, not a model-association fix.
  Do not use remaining force-envelope overlap as pad-map validation or silently
  modify the board.
  Manufacturing datum and physical sample comparison remain the design owner's
  electrical-library task. The model is suitable only as the approved provisional
  body visualization until that check is resolved.
- Top-bridge thickness and square riser approximation are illustrative. Hmax
  is respected, but detailed vertical/bend geometry is not qualified.

### L4 selected SRP1265A-330M

- Origin body/land center; nominal body envelope13.50x12.50x6.20mm,
  boundsX[-6.75,6.75],Y[-6.25,6.25],Z[0,6.20].
- Maker table confirms **lead-frame**, not non-lead-frame, construction for330M.
  Two grey bottom plates use nominal2.75x4.70mm atX[-6.75,-4.00] and[4.00,6.75],
  centeredY0. They sit within current copper3.10x5.00 atX±5.55 from MCP.
- Body corner chamfer0.60mm and terminal visual thickness0.12mm are explicitly
  illustrative, not maker tolerance values. Body startsZ0.12 over terminal plane;
  topZ6.20 preserves overall nominal package height. Fine lead-frame notch,
  moulded fillets, marking and solder are omitted. No electrical value inferred
  from appearance; BOM remains330M.

## Checks actually run

1. Refreshed shared project brief, memory protocol and electrical handoff;
   loaded electrical/Konnect instructions from preceding task. Brainstorming
   workflow treated this as a small already-described/approved fallback.
2. `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all -- PCB/_3d_search_20261020/provisional/power`
   before writes: no existing folder/files; changes confined to new folder.
3. Konnect `get_component_list` on canonical PCB: current MOD2 exact value and
   footprint, RSH1 selected shunt footprint and L4 330M footprint confirmed.
   `get_footprint_info(include_pads=true)` on all3 local footprints: PASS.
   RSH1 and MOD2 graphics: PASS. Initial L4 graphics request refused unsupported
   missing-fill detail; corrected pads-only read succeeded, no mutation/retry loop.
   Read-only local footprint metadata inspection additionally supplied L4 F.Fab.
4. `pdfinfo .../i1c-user-supplied-spec.pdf`: PASS,39pages. Poppler page renders
   visually inspected. Missing-font substitutions were reported; numeric
   mechanical dimensions and printed views remained readable.
5. `python PCB/_3d_search_20261020/provisional/power/generate_power_models.py`:
   PASS,3WRLs and inventory written inside scope.
6. `python PCB/_3d_search_20261020/provisional/power/verify_power_models.py`:
   PASS, independently re-parses actual emitted points/face indices rather
   than importing the generator. Checks VRML subset header/bracket balance,
   finite numbers, valid indices, every per-part mesh edge used twice,
   positive signed volumes, exact listed bounds,MOD2 six pin centers/diameters/
   lengths,L4 plate dimensions,RSH force-envelope length, absence of sense
   mesh parts, explicit omission text, absence of any Transform nodes and
   decoded actual-file vertices*2.54 versus independent dimension/pin expectations.
   All15part meshes pass. This is **not a general VRML grammar parser**, union
   solid validity check or native rendering test. Intentional overlapping simple
   parts are not fused; component-internal overlaps are not collisions between
   installed components.
7. Offline mesh preview generated from independently parsed emitted vertices,
   then inspected. Amber bodies/grey contacts visible; some pins/underside
   terminals occluded by body in tilted view. Native bottom/side views pending.
8. `python agent_harness/software/validate_context_memory.py`: FAIL/exit1,
   stale listed electrical/PCB/context sources (same existing condition).
   Current source identities inspected directly; no source snapshot rewrite.

No full project ERC/DRC, simulation, native KiCad rendering, geometric
interference, physical sample or hardware check was run by this asset worker.
No fabrication, fit or readiness claim follows from mesh checks.

## Next handoff

Primary design owner may stage the models using the zero-transform contract,
confirm native top/side/bottom views and preserve all non-model design data.
Hold physical/mechanical qualification, especially RSH1 sense-pad registration.
Replace provisional assets with exact qualified models when available; retain
provisional naming/color until replacement. No runtime/hardware action implied.

### RSH1 correction before association

Coordinator requested omission of the visibly misregistered approximated sense
feet. Generator, actual WRL, inventory, independent readback checks and preview
were updated; origin, body bounds and remaining force/riser envelope positions
were not moved. RSH1 has5mesh parts, not7; MOD2/L4 geometry was unchanged.
The obsolete RSH1 hash`C1E53B6CA3B87892BF3351CC65B8113EC80141332C6059AB1525345ABF6F8BF7`
is superseded by the table above and must not be staged.

Fresh commands after correction:
`python PCB/_3d_search_20261020/provisional/power/generate_power_models.py`
and `python PCB/_3d_search_20261020/provisional/power/verify_power_models.py`
both PASS. No protected KiCad, board/UI, pad, offset or origin changes.

### Unit representation revision after native connector preview finding

The primary coordinator reported a nested-Transform translation/size issue in
a separate connector asset. These power meshes had only one outerTransform,
but all3 were proactively regenerated with conversion baked into vertices
to remove parser-transform ambiguity. Their physical construction geometry,
datum, intended association and RSH1 sense omission remain the same. All3
file hashes changed; use only the current table above.

Fail-first evidence: the revised independent verifier was run on the previous
WRLs and returned exit1 at line36 with
`AssertionError: Transform nodes forbidden; bake conversion into vertices`.
The generator was then changed to emit vertex coordinates divided2.54 inside
plain Group/Shape nodes. Fresh generation and verification both returned exit0.
The verifier multiplies the actual emitted coordinates by2.54 before checking
the independent expected bounds, all6MOD2 pin centers,Ø1.02mm and3.68mm lengths.
All15part meshes remain closed with positive signed volume. Maximum rounding
error from eight decimal places is below0.000001mm check tolerance. Preview
and JSON inventories were regenerated from these current bytes.

Native power-model render/fit checks still belong to the primary design owner;
this asset-only revision has not touched any working/canonical board or library.
