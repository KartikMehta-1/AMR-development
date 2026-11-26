# Original provisional relay visualization — 2026-10-20

User approved original simplified dimensioned provisional models; coordinator
assigned only this new folder. These are **original box geometry**, not
manufacturer STEP conversions. No native CAD, KiCad design, association, UI,
shared handoff or source snapshot changed. Amber body colour and PROVISIONAL
filenames identify the visualization status. The CP file serves TWO separate
physical relays, K3 and K5; it is not a twin-relay module.

## Deliverables

| Reference | File | Bytes | SHA256 |
| --- | --- | ---: | --- |
| K1 | Panasonic_ACB36101_CB1a_T_P_12V_PROVISIONAL.wrl | 4149 | c80ce3309106904f1a6edb1d5688eeb0bc1782693dcd9896bc2da75b0977e58b |
| K3,K5 each | Panasonic_ACP331_CP1a_12V_PROVISIONAL.wrl | 4108 | aa03bcfdffb1cb45f749a74bf5ad7be675812d6b5361c29e0e6005cb4c9fe6f1 |

Generation sources: `generate_provisional_relays.py`, `inspect_drawings.py`.
Validation: `validation.json`, independent `check_flat_relay_wrl.py` and
`flat_readback_validation.json`; source-coordinate dumps and
`*_drawing_axes.png`; visual previews `*_PROVISIONAL_preview.png`.
Previews were inspected here. Native KiCad import/visual alignment remains the
coordinator's check; these PNGs are offline plots of the box specification.

## Coordinate contract

Generator dimensions are millimetres. Each serialized WRL vertex is an
**absolute coordinate divided by2.54**, in KiCad's legacy WRL unit of
0.1inch=2.54mm. All five meshes per file use flat IndexedFaceSet geometry,
with **no Transform, translation or Box nodes**. Actual stored coordinates
multiplied by2.54 recover the intended physical bounds and terminal centres.
Model X=footprint-local X; model Y=negative footprint-local Y; Z is positive
above board. Intended native association: **offset0, rotation0, scale1**.
Pin30/COM is XY origin on K1; project pad3/COM on CP is XY origin.

## Exact source and dimension reasoning

Original manufacturer DXFs acquired in `../../relays/` and unchanged:

- [ACB36101 original DXF](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acb36101.dxf),
  `Panasonic_ACB36101_original.dxf`, SHA256
  `03EC6119533A36FECD6F3D423B933551218800ED80A4BB3A8AECA8B27362FB1F`.
  Title CB RELAY, date2004-12-08,1:1,mm. Exact manufacturer CAD metadata lists
  this shared drawing for ACB36101 and other PCB Form-A variants. A drawn87a
  internal feature must NOT become a fifth terminal on this selected Form-A model.
- [ACP331 exact original DXF](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acp331.dxf),
  `Panasonic_ACP331_original.dxf`, SHA256
  `3948BE1AF6AA80AC69F30FDE929454786552E76A31F36CBA7653102F2ADE1093`.
  Title ACP331 / CP1a-12V, date2012-07-02,1:1,mm; embedded All Rights Reserved
  Copyright(C) Panasonic Industrial Devices Obihiro Co.,Ltd. retained in source.
- [CB catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf),
  ASCTB220E202410 printedp7, retained `PCB/_relay_selection_20261009/cb.pdf`,
  SHA256 `4E0336DB1782CE1528470DFB55FA1EAFC9754AB9B1F77DD7D8EF8DB2020A1507`.
- [Standard CP catalog](https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf),
  ASCTB225E202409 printedp5/PDFpage6, retained
  `PCB/_physical_maps_20261009/cp_standard.pdf`, SHA256
  `AB33DD6138A438BF4DA28A6D3566C5634505C1F342F0ADB58A5CF93EAED94CFB`.
  This standard CP source was inspected, not the adjacent power-type CPH drawing.

### K1 CB1a-T-P-12V / ACB36101

Nominal26x22x25mm body. Original DXF bottom-view body has X[-25.9999,0],
Y[-46.6132,-24.6132], terminal30 centre(-20.49995,-35.61315).
Subtracting the30 datum and mirroring X yields model body
**X[-20.5,5.5],Y[-11,11]mm**. Thus the earlier unresolved Y registration is
resolved as nominal DXF geometry:30 lies on the body Y centreline to drawing
numerical precision. This is not measurement of an actual relay or a new
manufacturer tolerance declaration.

Front-view body runs drawingY=-3.5..21.4998 =>24.9998mm, rounded to catalog25.
Lead tip=-8 =>4.5mm below body; shoulder step=-4.5 =>1mm below body.
The model conservatively places body at **Z1..26mm**, simple leads at
**Z-3.5..1mm**. The1mm separation represents the shoulder seating
interpretation; **exact installed seating Z remains HOLD**. Do not advertise
26mm as Panasonic's specified body height: the body itself is25mm tall.
Broad stamped shoulders, bevels, case radii and support details are omitted.
Rectangular terminal stems use nominal2.15x0.8mm sections, rotated90deg for87.

| Terminal | ModelXY mm | KiCad padXY mm |
| --- | --- | --- |
| 30 | 0,0 | 0,0 |
| 87 | -17.9,0 | -17.9,0 |
| 86 | -9.5,8.4 | -9.5,-8.4 |
| 85 | -9.5,-8.4 | -9.5,8.4 |

No87a leg. Existing3.2mm round-hole footprint is itself a draft substitute for
maker rectangular openings; visual pin alignment does not close that hold.

### K3/K5 CP1a-12V / ACP331

Model body **X[-12.4,1.6],Y[-6,7],Z[0,9.5]mm**, nominal14x13 footprint.
Exact DXF front drawing has mainbase=-13.2998, seating lip=-13.6998,
top=-4.19986 and leadtip=-17.1998. Therefore seated height9.49994=>9.5mm,
underbody offset0.4mm, and lead projection3.5mm. Catalog printedp5 corroborates
these dimensions. Simple amber box conservatively fills the0.4mm underbody gap;
it does not reproduce feet, rounded corners, case recesses or tapered terminals.
Lead boxes extend Z-3.5..0.4mm. Coil stems nominal1.0x0.3mm; contact stems
nominal0.4x1.5mm. These are terminal sections, NOT PCB-hole dimensions.

| Project pad | ModelXY mm | KiCad padXY mm |
| --- | --- | --- |
| 1 coil | -2.7,-4.5 | -2.7,4.5 |
| 2 coil | -8.7,-4.5 | -8.7,4.5 |
| 3 COM | 0,0 | 0,0 |
| 4 NO | -10.7,0 | -10.7,0 |

No NC or duplicate NO leg. Exact DXF pin centres were independently transformed
from its COM(-12.4,-28.6192) datum and agreed with these model centres after
rounding published nominal dimensions.

## Current footprint evidence and checks

Read-only Konnect `get_footprint_info(include_pads=true)` returned four pads on
each current local footprint, in footprint-local coordinates, matching the
tables above. CP initial request with graphics was refused for missing graphic
fill; pads-only retry succeeded. No mutation attempted. CP Fab rectangle read
only as a fallback confirms[-12.4,-7]..[1.6,6] in KiCad XY.

Source footprints under `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power.pretty/`:

- Panasonic_CB1a_ACB36101_ROUND_DRAFT.kicad_mod SHA256
  `3C91A34C849D27A6C8843ABB0101FC0381005FB43709B444F9323CC15A34E3A2`.
- Panasonic_CP1a_ACP331_DRAFT.kicad_mod SHA256
  `186F49B1561D4578900EA30A1D9EA61C8CA90587AE24F6BD170BEDDF9A29BCF1`.

Executed source-only commands:

1. `python PCB/_3d_search_20261020/provisional/relays/inspect_drawings.py`:
   PASS, decoded original Shift-JIS DXFs; zero unsupported entities. K1 has
   LINE211/ARC38/CIRCLE5/TEXT38; CP LINE166/ARC33/CIRCLE3/TEXT12.
2. `python PCB/_3d_search_20261020/provisional/relays/generate_provisional_relays.py`:
   PASS, original source SHA checks, source entity body/height/pin checks,
   eight pin-centre comparisons to current native pad values, generated WRL
   readback of all ten flat meshes, bounds, positive dimensions and mm conversion.
   Numerical0.001mm source rounding allowance is a parser comparison threshold,
   NOT a manufacturer part tolerance.
3. `python -m py_compile PCB/_3d_search_20261020/provisional/relays/inspect_drawings.py PCB/_3d_search_20261020/provisional/relays/generate_provisional_relays.py PCB/_3d_search_20261020/provisional/relays/check_flat_relay_wrl.py`:
   PASS. SHA256/byte counts captured for both delivered WRLs.
4. Source/preview images visually inspected. Native VRML importer and actual
   saved-board association/reopen were NOT run by this worker.

### Flat-mesh correction and fail-first evidence

Coordinator reported native J8 preview evidence: nested WRL scaling compressed
translations while Box sizes appeared right. The initial relay files used the
same nested Transform pattern. The previous checker examined nominal Box
arguments and was insufficient to establish native importer behaviour.
The old Transform-based files, hashes53ad865c... and5f917244..., are superseded
by the flat files in the deliverables table; do not use cached old bytes.

Before editing the generator, the independent check was added and run:

`python PCB/_3d_search_20261020/provisional/relays/check_flat_relay_wrl.py`

Result **exit1**, both actual old files failed specifically:
`Transform node forbidden: serialize absolute vertices`.

Only serialization was then changed. Source dimensions, body positions,
provisional seating interpretation, terminal sections, colour and association
coordinate contract are unchanged. All meshes have eight absolute vertices
and six closed outward quads. No child/parent scene transforms remain.

`python PCB/_3d_search_20261020/provisional/relays/generate_provisional_relays.py`
then passed. The independent command
`python PCB/_3d_search_20261020/provisional/relays/check_flat_relay_wrl.py --save`
returned **exit0, two PASS**. It imports no generator dictionaries or scale
constant: it decodes actual serialized vertices times literal2.54 and compares
to independently listed body min/max, terminal centres and lead Z bounds.
It also rejects any Transform/Box node, requires exactly five named meshes,
checks eight distinct vertices, six outward quads and closed twelve-edge meshes.
Updated compile check passed for all three Python files.

These checks establish source/file geometry, not a newly observed native relay
preview. The coordinator must repeat native import on the revised file hashes.

The resumed shared project briefing/protocol/electrical handoff and electrical/
mechanical skills were read. The earlier context validator already reports
stale snapshots; no source hashes or shared context were rewritten. No source
changes require ERC/DRC here. No simulation or physical validation performed.

## Known limits and next handoff

These models communicate nominal body space and terminal positions only. No
manufacturer tolerance stack, sample-fit, lead finish, solder fillet, slots,
current, thermal, clearance, mechanical retention, safety or fabrication
qualification is claimed. No restricted STEP or proprietary 3D geometry reused.
The retained manufacturer drawing notices remain applicable to the original
sources; no open redistribution license for those sources is asserted.

Coordinator: import these PROVISIONAL assets with identity transforms, verify
native appearance and pad registration, preserve all other board nodes, then
record actual association and reopened persistence separately. K1 installed Z
must remain explicitly provisional even after a successful native import.
