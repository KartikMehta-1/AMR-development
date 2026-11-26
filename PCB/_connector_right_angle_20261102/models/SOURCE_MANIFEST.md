# DS1013 right-angle candidate models — 2 November 2026

Write scope: this asset directory only. No canonical native schematic, PCB,
footprint, library or shared documentation was changed by this asset task.
These are original drawing-derived **provisional visualization** meshes, not
manufacturer STEP files and not manufacturing/fit qualification.

## Current recommendation and unresolved orientation

**Follow-up evidence:** the exact Rapid20RSIB-B-0 product photograph was
downloaded and inspected. Its central key gap is on the long wall opposite the
PCB-tail/seating side, visually supporting **KEYTOP**. Select KEYTOP for the
explicitly provisional source prototype. The40-contact choice is a family
inference. Keep physical harness, factory contact numbering and cable-mating
qualification on HOLD. See`photo-orientation-evidence.md`; no WRL geometry
changed. The earlier unresolved-candidate discussion below explains why this
photo supports a visual choice without establishing a controlled maker datum.

The manufacturer family drawing does not label factory contact numbers or
explicitly establish the right-angle key's top-versus-bottom orientation in the
selected project view. Four candidates are supplied:20 and40 contacts, each
with KEYTOP and KEYBOTTOM. **Do not silently choose a variant or treat either
as supplier-qualified.** Parent must resolve that physical orientation before
freezing the harness/contact-grid drawing. Key-side choice does not alter the
numeric body envelope or solder-tail grid.

Both retain project pad1(0,0),pad2(0,2.54),odd/even pairs along+X every2.54mm.
Mating axis is LOCAL footprint−Y, which becomes global+Y at board rotation180.
Model coordinates:X=LOCALX,Y=−LOCALY,Zup. No factory pin1 claim is made.

## Dimension interpretation

Primary source:
[CONNFLY DS1013 maker PDF](https://en.connfly.com/static/upload/file/pdf/DS1013.pdf),
page1, drawingC-DS1013-XXXX-X-X-G, RevG2018-08-24. The cached project PDF
`PCB/_cost_migration_20261030/evidence/connfly-ds1013.pdf` was inspected at5×;
`source-ra-side-crop.png` records the R/A dimension view used.

-20contact body length A33.00mm, end-contact span C22.86mm.
-40contact body length A58.40mm, end-contact span C48.26mm.
-9.1mm is the cross-section dimension: it becomes **heightZ** when right-angle.
-8.8mm is shroud axial depth, carried from the common family body.
-13.8mm is the R/A projected overall distance from far bent-pin **outer rear
edge** to the mating face. It is not height and is not measured from a pad
centerline. The far project row centerY2.54 plus halfpin0.32 gives rear edgeY2.86.
Thus mating faceY=2.86−13.8=**−10.94**; bodyrearY=−10.94+8.8=**−2.14**.
-2.9mm is the solder-tail projection below the board, **not** the mating-contact
height. Contact heights are not directly dimensioned. The candidate models
centre the2.54mm contact pair within9.1mm cross section: lowerZ3.28,upperZ5.82.
This is explicitly an inference pending a controlled detailed drawing or sample.
-0.64±0.05mm square contact;2.54mm row/column pitch; recommended finished hole1.02mm.

The outer-edge13.8 interpretation is visible in the enlarged crop: its upper
extension line touches the outside of the upper bent contact, while the2.54
dimension uses the two centre lines. Earlier provisional centreline-based
−11.26 and lower-contact2.9 suggestions are superseded by this inspected result.

| Header | LOCAL body X | LOCAL body Y | Body Z |
|---|---|---|---|
| J8,20contacts |−5.07..27.93|−10.94..−2.14|0..9.1|
| J10,40contacts |−5.07..53.33|−10.94..−2.14|0..9.1|

Including solder tails, the model envelope is Xasabove, MODEL Y−2.86..10.94,
Z−2.9..9.1. Maximum production tolerances are not represented by the nominal
visualization; parent should choose courtyard/service allowances independently.

## Attach and validate

`model-mapping.json` supplies all transforms and hashes. WRL vertices are
explicit flat meshes in mm/2.54: attach **scale1,rotation0,offset0**. KiCad applies
the native footprint's placement/angle. These are horizontal mating headers,
not rotated stock vertical models.

`verify_ra_models.py` reads actual saved WRLs independently. It verifies finite
coordinates, units/bounds,facet indices,hashes,every20/40 solder-tailXY centre,
0.64mm square tails, the named key opening and opposite solid wall. It writes
`geometry-checks.json` and `right-angle-candidates-preview.png`. The latter is a
simple source-mesh projection, not native KiCad rendering evidence.

## Deliberate omissions and handoff

Internal1.1mm wall thickness,4.5mm key gap,1.5mm mating-tip setback, square bends,
and simplifications to moulded details are illustrative. No actual socket,
cable, strain relief, mating face factory numbering, continuity test or service
envelope is supplied. No current rating, safety integrity or fit approval is
implied by a visible model. The parent owns attachment, footprint geometry,
preservation checks, native rendering and supplier/sample orientation closure.

Original generated geometry is supplied for the project. Manufacturer drawing
rights remain with CONNFLY; no source CAD, logo or artwork is embedded in WRLs.
