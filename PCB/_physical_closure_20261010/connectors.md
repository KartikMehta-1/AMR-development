# J2 / J8 / J10 source-design footprint handoff

2026-10-10. Embedded hardware specialist. Primary alone integrates canonical
native schematics/library/shared records. These candidates are READY for bounded
source integration/review, not qualified for fabrication or energizing. No model
question to Kartik remains for these fixed packages. No adapter substitution is
needed. The electrical-PCB skill drove exact package/pad checks; PDF skill drove
actual drawing render/inspection instead of relying on extracted text.

## Current source and manufacturer identity

Read primary baseline `PCB/_design_completion_20261010/verification.json`:
194 components,137 named nets,181 assigned footprints,ERC0; J2/J8/J10 blank.
This is primary's source-only baseline, not a new specialist ERC run.
Inspected current native Sheet07, connector-plan allocations, physical-map record.
Sheet07 SHA256 CBAB4A7721E6B0F7434964E512A087FE2AF88A4D9F85CC0D943DBD4E08CA2F0A.
No canonical source was edited here. Shared context/role/skills refreshed;
context-memory validator FAIL existing source snapshot differences, not rebased.

Maker identities visually inspected:

| Source | Local artifact | SHA256 |
| --- | --- | --- |
| Phoenix1720796, maker datasheet11.10.2012, page4 drilling/body drawing; exact2-pole item, parameterized family picture | phoenix1720796-2012.pdf | A7F52D2356B9A8F45DDCBCBA056BFCC2C35E982CEEF53024397A6C51E38ED480 |
| Molex SDA-90130 PSD001 CA4,2019-06-07, straight drawingpage1 and selectionpage2 | molex-header-CA4.pdf | 63E44BB064D4E65E266CF7816219F3FBD7FF304B31F753EBECF3FB2178EF8F18 |
| Molex SD-90142 PSD001 P1,2019-05-14, mating housingpage1 | molex-housing-P1-mirror.pdf | B282F7FA8368EA82E9267EF6E9D0E25162B97AD76A691510D117A061D3C5299B |

[Phoenix exact maker PDF mirrored by DigiKey](https://media.digikey.com/pdf/Data%20Sheets/Phoenix%20Contact%20PDFs/1720796.pdf),
[Molex exact family maker drawing CA4 mirror](https://www.allelcoelec.com/datasheets.1c/0901308212.pdf),
[Molex housing P1 maker drawing mirror](https://store.comet.bg/download-file.php?id=29322).
Current [Molex CA6 manufacturer drawing](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90130/901301210_sd.pdf)
was text-accessible but direct localdownload timed out; its dimensional text agrees
with CA4 for selected20/40 versions. Full CA6 visual delta remains HOLD before
fabrication. CA6 stated change removes obsolete variants; do not treat that note
alone as proof no dimensional change. Phoenix current1720796 nominal32A source
supersedes historical41A rating; old drawing is used for geometry only.

Corrections to earlier text-only packet: Phoenix14.29mm is body HEIGHT, not
PCB-plane depth. Actual depth29.25mm. Molex10.90mm is body HEIGHT, not footprint
width/depth. Molex outer top-view lock envelope is9.75mm; core depth8.20mm.
The four Phoenix gallery assets93736/97162/7314/30328 are derating plots, not
drilling diagrams; generic dimensions.jpg is only a pictogram. None establishes
pad coordinates.

## J2: six active solder legs, two potentials

PCB header1720796 PC5/2-GF-7,62; mating plug1777833 PC5/2-STF1-7,62.
Candidate `Candidates.pretty/PhoenixContact_PC5_2-GF-7.62_1720796_6Leg_2012.kicad_mod`.
Coordinates mm, component/top view, +Xright/+Ydown. Adopt rear solder-row origin;
connector mouth/front extends toward +Y. Drawing has no factory electrical
polarity/1/2 labels: the following is an explicit PCB-A DESIGN pin assignment,
not a claim of manufacturer polarity. PCB marking and harness map must carry it.

| Electrical pad ID | Coordinates | Net |
| --- | --- | --- |
| 1 repeated THREE times | (0,0),(0,5.08),(0,7.62) | DRIVE_SW_POS |
| 2 repeated THREE times | (7.62,0),(7.62,5.08),(7.62,7.62) | PACK_NEG |
| unnumbered NPTH | (-8.06,10.42),(15.68,10.42) | mechanical mount only |

Maker gives pitch7.62; three collinear legs per pole. Longitudinal row offsets
0/5.08/7.62, not an invented regular3x2 grid. MountX=-8.06 and A+8.06,
where A=7.62. MountY=12.25-1.83=10.42. Signal holes nominal1.3mm; mechanical
holes3.2mm. Candidate active copperpads2.1mm gives nominal0.4mm annulus, an
engineering default rather than vendor copperpad requirement. All six are PTH;
only mount holes NPTH. Repeated KiCad IDs join all three legs to their potential.
Do not use a two-pad stock Phoenix footprint or six independent schematic pins.
Do not multiply connector current by three legs.

Body bounding envelope X[-11.86,19.48],Y[-1.83,27.42] =31.34x29.25mm.
Conservative0.60mm courtyard beyond envelope. Fab rectangle represents bounding
envelope, not undocumented detailed moulding/slot shape. No guessed3D model.
For a person in front looking directly into the mouth with PCBuppermost, this
chosen top-view leftpole appears on their RIGHT: pin1 DRIVE_SW_POS right,
pin2 PACK_NEG left. Looking from rear cable entry reverses that visual order.
Verify against PCBmark1 and electrical continuity; do not assign by housing color.

HOLD: oldgeometry vs current production sample/revision; PCBfastenerclearance,
wire/mating clearance; fused branch warm current, solder copper and return path.
Keep nominal32A/currentderating separate from native-source geometry readiness.

## J8 / J10: retained exact C-Grid III vertical headers

J8=90130-1120, mate90142-0020; J10=90130-1140, mate90142-0040.
Both use contact90119-0109 previously selected for22/24AWG (actual insulation and
crimp tooling still qualification). Do not substitute right-angle/void/gold
variants based on similar names. Makerpartpages:2rows,vertical TH,3A/contact,
2.54mm pitch,1.6mm recommended board,2.90mm tail; no locator/retention pegs.

Candidates:

- `Candidates.pretty/Molex_90130-1120_2x10_P2.54mm_Vertical_CA4.kicad_mod`
- `Candidates.pretty/Molex_90130-1140_2x20_P2.54mm_Vertical_CA4.kicad_mod`

Header drawing mating/component top view puts CKT1upperleft,CKT2lowerleft.
Candidate uses this paired odd/even map: for k=0..9 or0..19,
pad2k+1=(2.54k,0), pad2k+2=(2.54k,2.54). Continuation is the retained project
odd/even interface contract with drawing-anchored firstpair; drawing labels only
CKT1/2, not every cavity. Require harness manufacturer/sampled cavity marking
and point-to-point test before harness release, rather than pretending all40
numbers were individually printed by the maker.

| Item | J8 | J10 |
| --- | --- | --- |
| Lastpair | 19=(22.86,0),20=(22.86,2.54) | 39=(48.26,0),40=(48.26,2.54) |
| Bodylength B | 27.74mm | 53.14mm |
| Fab envelope X | -2.44..25.30 | -2.44..50.70 |
| Fab envelope Y both | -3.605..6.145 | -3.605..6.145 |
| Hole/copperpad | 1.00mm/1.70mm | 1.00mm/1.70mm |

A=22.86/48.26 first-to-last pair; B=A+4.88,C=A+3.04. Bodydepth9.75±0.30
includes lockfeatures; maincore8.20±0.20 centered about pair midpointY1.27.
Candidate Fab is conservative bounding rectangle, NOT an exact keyway/lock
contour. Courtyard incorporates B+0.20/Ydepth+0.30 tolerances plus0.50mm.
No IDC body/model reused; no guessed locatingholes. Pad1 rectangular marker.

Critical mating orientation: SD-90142 housing drawing looks into mating cavities
with its pronounced centralpolarizingtab BELOW; CCT2 is upperleft and CCT1 is
lowerleft. This is a different face/view than PCBheader drawing. In that housing
view, upperrow2,4,...20/40; lowerrow1,3,...19/39. Its rear wire-entry view with
tab still down reverses columns: upperrow20/40,...4,2; lower19/39,...3,1.
Never transpose numbers simply because two face drawings appear mirrored.
Generate both-end harness records with the stated view and cavity1 marker.

Do not renumber current schematic nets. Particularly preserve J8.17/.18 floating
remoteEOL pair, J8.11 protected5V notground, J10.39 PCB-BLOCAL3V3 not PCB-A3V3,
J10.31/.32 floating reset pair.3A/contact is a part maximum, not automatically
warm-bundle qualified load/current sharing permission.

## Exact checks and handoff

Publicdownloads bounded --connect-timeout10/--max-time25; headerCA4/Phx2012/
housingmirror succeeded. Direct Molexhousing download failed25s/0bytes; mirror
resolved it. Poppler renders inspected complete relevant drawing pages and
Phoenixdrill detail. BundledPython lacksfitz; installedPoppler was used instead.

`C:/Program Files/KiCad/9.0/bin/python.exe check_connectors.py`: PASS KiCad9.0.6
FootprintLoad for allthree; exact physical counts20/40/8, electricalIDs20/40/2,
all coordinates and drills compare expected. `candidate-check.json` records pads.
Initial inlinePowerShellPython failed quoting, then dedicated script passed.
`kicad-cli pcb export pdf ...`: PASS isolated unconnected board rendered; preview
inspected. No canonicalnetlist/ERC/DRC changed or hardware tests run. No3Dmodel
or exact detailed lockingcontour claimed. Isolatedpreview is not canonicalPCB.

Primary next step: copy candidate content into assigned native projectlibrary
usingapply_patch, preserve existing pad/net contracts, assign J2/J8/J10 package
fields, compare194/137 connectivity and ERCbaseline plus3footprintassignments.
Review mechanical mating/fastening clearances when layout begins. Beforefab:
currentdrawing/sample-fit delta and harness cavitynumber/continuity release gates.
No reason to hold native source implementation waiting for new user model photos.

## J4 extension: distinct XT30 family, explicit polarity hold

Parent authorized this bounded extension after integrating the frozen J2/J8/J10
candidates. No changes were made to those three candidates or canonical natives.
Recommendation: legacy AMASS XT30PW-M horizontal PCB male, with proposed XT30U-F
cable socket (exact mate compatibility remains sample/drawing qualification), as
a mechanically distinct compute-output family from J1 XT60, J2 PC5,
J3 Micro-Fit and J6 Mini-Fit. This avoids accidental direct cross-mating among
those selected families; it does not identify or qualify the Orin carrier input.
XT30 remains polarized/friction-fit, not a vibration latch or hot-plug connector.
The powered male contacts are exposed when unplugged: retain fuse protection,
provide a recessed/shrouded service position and prohibit live unplugging.

Exact maker documents inspected:

- [AMASS XT30PW-M V1.2 specification, distributor mirror](https://store.comet.bg/download-file.php?id=30571),
  `amass-XT30PW-M.pdf`, SHA256
  C57B5A373507B2CD0004DBD3E043448347B5FF8E95D6435D61A409C81CDCF185.
  First-page drawing is the exact legacy part; 15 A rating, 30 A momentary,
  500 V DC, 5 mm contact spacing, support-hole spacing 11 mm and longitudinal
  offset 10 mm, support holes 1.0 mm, power holes 1.7 mm.
- [Current AMASS XT30PW-M30 2025V0 specification](https://www.china-amass.net/uploads/32.XT30PW-M30-SPEC-2025V0.pdf),
  `amass-XT30PW-M30-2025V0.pdf`, SHA256
  475A4AA380F31DFF1962C9EFA578B63C966701D755EAE6188739A76B46AD25EF.
  Current page substitutes model XT30PW-M30.G.Y/.G.B. Its actual drawing has
  2.45 mm support-to-contact X offset, 1.10 mm support and 1.80 mm power holes;
  20 A rating is conditional on 16 AWG and temperature rise <=85 K, 80 V DC,
  100 cycles. Do NOT treat M30 as dimensionally identical to legacy XT30PW-M.
  The webpage says 20 cycles whereas this specification says 100; use exact
  selected revision, not blended claims. Both nominal ratings exceed 5 A but
  neither establishes this board's warm/inrush/fuse qualification.

Installed KiCad 9 stock footprint
`Connector_AMASS:AMASS_XT30PW-M_1x02_P2.50mm_Horizontal` was read and parsed.
Despite its name, actual contact pitch is 5.00 mm, not 2.50 mm. Its component
top-view coordinates (+X right, +Y down; mating mouth extends toward -Y) are:

| Stock pad ID | Position mm | Stock printed polarity | Current J4 native net |
| --- | --- | --- | --- |
| 1 | (0,0) | NEGATIVE | ORIN_PWR_POS: mismatch |
| 2 | (-5,0) | POSITIVE | PACK_NEG: mismatch |
| blank support pads | (-8,-10),(3,-10) | mechanical only | no net |

Stock power pads are 3.5 mm with 1.9 mm drill (0.8 mm nominal annulus);
support pads 1.4 mm with 1.0 mm drill. Maker legacy drawing verifies nominal
5/11/10 spacing and hole diameters; its centering of the power pair relative
to supports is pictorial, not an independently toleranced 3 mm offset.
Current M30 makes its different 2.45 mm offset explicit. Stock support pads are
unnumbered plated holes, not additional electrical pins. Body/courtyard is the
installed legacy footprint geometry; no current M30 shape/model is claimed.

Never directly assign this stock footprint to J4 with its present net map.
Prepared ONLY a source candidate, not yet polarity-qualified for integration:
`J4_Candidates.pretty/AMASS_XT30PW-M_J4_Pos1_Neg2_MAP_HOLD.kicad_mod`.
It preserves the installed legacy geometry, printed +/- and model, but swaps
electrical pad IDs so project pad1=(-5,0) is positive and pad2=(0,0) negative.
This is explicitly a project pin-number contract; maker drawings give no pin
numbers or legible +/- assignment, so installed-library silk is not elevated
to manufacturer polarity proof. Power pad2 remains the stock rounded rectangle;
use the clear +/- marking, not pad shape, to identify polarity.

`C:/Program Files/KiCad/9.0/bin/python.exe PCB/_physical_closure_20261010/check_j4.py`:
PASS stock and candidate parse, exact four pad coordinates/drills and intended
ID swap. `j4-check.json` contains the tuples. TME drawing URL returned HTTP403;
the exact maker V1.2 mirror and direct current maker PDF downloaded successfully
with 25-second bounds; full drawings and detail render were inspected.

Precise remaining HOLD: before promoting the J4 candidate to exact manufacture
status, obtain legible maker polarity/cavity evidence or continuity of the exact
part/mate with molded +/-; verify the selected legacy vs M30 PCB-fit revision.
No user model question is needed for preliminary source placement; no voltage
or carrier-input assumption is closed by selecting XT30. The primary may keep
this explicitly marked MAP_HOLD candidate out of native assignment until that
release evidence is available. The three earlier candidates remain frozen.
