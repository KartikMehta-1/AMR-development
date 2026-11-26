# Original provisional Molex visualization models

2026-10-20. User approved simplified dimensioned provisional assets. Write set:
this folder only. The generator and WRLs are original project assets made from
dimensional facts; no third-party STEP/WRL geometry was copied. These are not
manufacturer-authored or mating/production-qualified models. Source drawings
retain their manufacturer copyright and notices; no license to redistribute
the drawings is newly asserted. Existing unlicensed STEP candidates are unused.

## Native preview correction: flat absolute meshes

The coordinator's native KiCad J8 preview **FAILED** for the original nested
Transform/Box encoding: apparent body dimensions were plausible, but terminal
translations compressed by approximately0.3937, giving about1mm pitch instead
of2.54mm. The earlier mathematical VRML parser applied standard transform rules
and therefore did not detect the native integration failure. A native importer
nested-scale/translation interaction is the working hypothesis, not a proven
KiCad code-level root cause.

All three assets are now serialized as flat absolute `IndexedFaceSet` meshes,
with every vertex coordinate divided by2.54 and **no Transform nodes**. The
original nominal box/position source data and dimensions are unchanged. This
removes the observed transform-composition dependency rather than attempting to
compensate with different geometry or native association settings. Updated
native preview remains required; software checks alone do not close this issue.

Fail-first evidence: `python .../test_flat_wrl.py` returned exit1 with three
expected failures against the original J8/J10/J3 files (`Transform nodes
prohibited after native translation-scaling failure`). After the serialization
change, the same tests passed. The tests read actual absolute mesh vertices
under KiCad's2.54mm-per-unit contract, with independently specified body and
terminal dimensions; they also check closed topology and outward winding.

## Assets and source dimensions

| Ref / asset | Drawing-verified nominal geometry (mm) | Limits |
| --- | --- | --- |
| J8 `Molex_90130-1120_J8_PROVISIONAL.wrl` | 20 terminals, 2.54 pitch both axes; A22.86/B27.74/C25.90; core depth8.20; outer lock envelope9.75; height10.90; cavity opening C x6.35, depth7.60; square pins0.65, projection above cavity floor6.75, tail2.90 | Original simplified open shroud; amber translucent rectangular lock envelope, not actual latch geometry |
| J10 `Molex_90130-1140_J10_PROVISIONAL.wrl` | 40 terminals; same section/pitch; A48.26/B53.14/C51.30 | Same simplifications as J8 |
| J3 `Molex_43650-0215_J3_PROVISIONAL.wrl` | 2 solder tails, pitch3.00; square0.64, length3.18 below PCB; outer body9.65 x4.37 x9.90 | **Envelope only**, visibly translucent; no guessed cavity, above-floor terminals, latch or plastic peg geometry |

J8/J10 cavity floor Z=10.90-7.60=3.30, pin tips Z=3.30+6.75=10.05;
side wall thickness=(8.20-6.35)/2=0.925 and end walls=(B-C)/2=0.92.
These are geometric derivations from the nominal section/table, not extra
manufacturer tolerances. Molded feet, taper and pin-tip chamfers are omitted.
The 9.75 amber bounding box conservatively represents the occupied lock
envelope without inventing undimensioned protrusion locations. It is not solid
housing material. Mating plugs, cables, extraction and service volumes omitted.

J3 drawing gives peg **hole** diameter1.27 and peg center span9.00, offset1.96;
hole diameter does not establish plastic peg diameter or length. The model omits
pegs; `geometry.json` records their expected centers only. The drawing's1.20
latch projection and native Fab's1.40 projection have not been reconciled, so no
latch geometry is represented. J3 is deliberately a smaller verified subset.

## Provenance

- J8/J10: Molex `SDA-90130 PSD001 CA4`, released2019-06-07, sheet1 straight-header
  section/dimension tables and sheet2 fully-loaded straight/tin selection.
  Existing retained [maker drawing mirror](https://www.allelcoelec.com/datasheets.1c/0901308212.pdf):
  `PCB/_physical_closure_20261010/molex-header-CA4.pdf`, SHA256
  `63E44BB064D4E65E266CF7816219F3FBD7FF304B31F753EBECF3FB2178EF8F18`.
  Both existing rendered pages visually inspected in this task.
  [Current maker CA6 URL](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90130/901301210_sd.pdf)
  is an update lead; full CA6 visual revision comparison remains unverified.
- J3: Molex `SD-43650-006 F1`, sheet1of1, exact finish-A part43650-0215,
  revision addition43650-0730 dated2012-07-20. Retrieved from
  [Official Electronic maker drawing mirror](https://www.official.cz/static/_dokumenty/6/3/6/0/43650-xx15_17_sd.pdf),
  retained here as `43650-xx15_17_sd.pdf` (SHA256
  `E80FBE8A03ABEEF9B545004AE934CCF1DCD24EA402A85066111C3402669709DF`).
  Rendered `j3-drawing.png` and visually inspected the full sheet, including
  section, component-side drill pattern, table, notes and title block. Nominal
  facts are transcribed; the drawing artwork is not embedded in the WRL.
- KiCad MCP `get_footprint_info(include_pads=true,include_graphics=true)` read
  exact project J8/J10 library footprints and installed exact-name J3 footprint.
  These established local grid/Fab registration. A later guessed frozen-library
  path returned `Footprint file not found`; no fallback mutation occurred.
- Saved canonical board registration was then read with a read-only S-expression
  inspector, because a library query cannot verify its embedded placed copy
  and live IPC is not saved-file evidence. `registration.json` captures the
  actual local pads and poses; no protected file was edited. All 62 electrical
  terminal centers and both J3 NPTH centers were verified. J3 saved pads are
  (0,0)/(3,0), NPTH(-3,-1.96)/(6,-1.96); J8/J10 paired banks are
  (2.54k,0)/(2.54k,2.54). Electrical/mating pinout acceptance is still open.

## Coordinate and association handoff

Source geometry is authored in millimetres; every emitted absolute mesh vertex
is divided by2.54 to convert to KiCad's legacy0.1-inch VRML unit. The revised
files contain **no Transform nodes**. Native association should initially use
**scale1/1/1, rotation0/0/0, offset0/0/0**. Do not apply any conversion scale again.
ModelX=footprint-localX; modelY=-footprint-localY; Zpositive above PCB.
PCB plane Z0. Saved component poses belong to the footprint, not the WRL.

| Ref | Model-space bounds X / Y / Z (mm) |
| --- | --- |
| J8 | -2.44..25.30 / -6.145..3.605 / -2.90..10.90 |
| J10 | -2.44..50.70 / -6.145..3.605 / -2.90..10.90 |
| J3 | -3.325..6.325 / -1.90..2.47 / -3.18..9.90 |

## Exact checks

- `node PCB/_3d_search_20261020/provisional/molex/generate_models.cjs`: PASS.
  Generated3WRLs, saved-pad registration and explicit source/dimension geometry.
  Generator asserts actual saved terminal grids, J3 NPTH centers, positive
  dimensions and unchanged board bytes across generation.
- `python PCB/_3d_search_20261020/provisional/molex/validate_and_preview.py`:
  PASS on revised flat meshes. Independently parsed emitted VRML node vocabulary,
  converted absolute vertices back to millimetres, compared body bounds and
  all62terminal centers to saved footprint local pads. Mesh counts26/46/3;
  max XY error <1e-12mm (decimal rounding only). This is a limited parser, not a general
  renderer conformance certificate. Results in `validation.json`.
- `python -m unittest discover -s PCB/_3d_search_20261020/provisional/molex -p 'test_*.py' -v`:
  PASS2tests, covering J8/J10/J3. Rejects nested transforms; independently verifies
  actual absolute-vertex body dimensions, header2.54mm pitch/J3 3.00mm pitch,
  terminal cross-sections/Zlimits, closed triangle edges and outward winding.
- Software preview `models-preview.png`: top and underside views inspected.
  Caption distinguishes amber envelopes and J3 limited geometry. A renderer's
  transparent-surface ordering is not evidence of exact molded plastic.
- `Get-FileHash` on all3WRLs: hashes below. Canonical board SHA256 before/after:
  `B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
- `python agent_harness/software/validate_context_memory.py`: FAIL for already
  stale listed sources. Current common briefing/protocol/electrical handoff,
  role and skill refreshed; task/current source evidence inspected. No context
  or snapshot write.
- Native KiCad import/preview: original J8 **FAILED**, as reported by the
  coordinator; revised flat meshes **NOT RUN** by this asset worker. Board
  association, reopen persistence, DRC/ERC, physical sample/mate/peg/tolerance
  checks: **NOT RUN** by this asset worker.

| WRL | Bytes | SHA256 |
| --- | ---: | --- |
| J8 | 20323 | `A5ADC61AD5291F9A03C5C64225C3B2790AD8C58B72A059D80D6E8A748CF3B01B` |
| J10 | 36039 | `D670D4B58C1085331C2F283A9387B1DC39C828A126C3257BEE5F8B16E94E4B3C` |
| J3 | 2540 | `00AC0034DDFE0B3AC6CD3C5798F4ABC315A7C33F54440E40E26EE2AA7835DDA8` |

Next owner: coordinator/native writer qualifies rendering, seating, orientation
and terminal registration on the isolated copy before any model-only promotion.
Retain `_PROVISIONAL` filenames and the J3 omitted-geometry warning. These models
do not remove drawing-revision, supplier, pinout, sample-fit, mating-envelope,
electrical, routing or fabrication holds.
