# Remaining connector STEP candidates — 2026-10-20

Scope: asset acquisition and provenance for J3/J6/J8/J9/J10 only. No protected
KiCad files, native CAD, model associations, UI or global configuration changed.
J1/J4 were not revisited. The design owner retains model acceptance authority.

## Retrieved files

| Ref / local filename | Pinned source | Bytes | SHA256 |
| --- | --- | --- | --- |
| J6 / `Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical.step` | [FORT public Git LFS asset](https://media.githubusercontent.com/media/formicidae-tracker/hardware/5b95920885a238836ff33853553c55e9d22c469b/ecad/lib/fort.3dshapes/Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical.step) | 126944 | `D554BB3728273FABDA8E977794E79BE847D95DE3337F8503211910BBF143B883` |
| J9 / `MiniFit-JR-5569-08A2_2.step` | [FORT public Git LFS asset](https://media.githubusercontent.com/media/formicidae-tracker/hardware/5b95920885a238836ff33853553c55e9d22c469b/ecad/lib/fort.3dshapes/MiniFit-JR-5569-08A2_2.step) | 469702 | `20BC7601E466C5023D77CBC547A219D491C6096B1C17075B7C47FD99F3928B7B` |
| J3 / `Molex_Micro-Fit_3.0_43650-0215_1x02_P3.00mm_Vertical_LICENSE_HOLD.step` | [Public KiCad library asset](https://raw.githubusercontent.com/sebmalissard/kicad-my-libs/622eee12a5707e20be0b06a8c67999a3df8fb1c3/packages3D/Connector_Molex.3dshapes/Molex_Micro-Fit_3.0_43650-0215_1x02_P3.00mm_Vertical.step) | 499085 | `AE2935D23348BAA67AA654058DF632475F8AE6455967406BA988E159900598B5` |

All downloads completed without authentication, account/consent changes or bypasses.

## Provenance and rights

J6/J9: [FORmicidae Tracker hardware](https://github.com/formicidae-tracker/hardware/tree/5b95920885a238836ff33853553c55e9d22c469b)
is the hardware-blueprint repository of the FORT research tracking system.
Its [LICENSES declaration](https://github.com/formicidae-tracker/hardware/blob/5b95920885a238836ff33853553c55e9d22c469b/LICENSES)
states ecad/mcad files use CERN OHL v1.2 unless otherwise specified. The exact
178-byte declaration is retained as `LICENSES.formicidae-tracker.txt`.
No manufacturer-authored provenance is established. These are FreeCAD/kicad
StepUp conversions with author fields `kicad StepUp` / `ksu MCAD`, dated
2018-11-14 (J6) and 2018-03-27 (J9). Apply the source license requirements to
any later redistribution; this manifest does not supply a release clearance.

J3: sebmalissard/kicad-my-libs has a README but no repository license declaration
in the inspected full tree. Original addition commit
`d480a6cbbd5094470db64914466701b424af2c01`, 2020-11-15, says it adds this exact
connector. STEP header names `Molex Micro Fit 3.0 - 2 Pin - 43650-0215.STEP`,
SolidWorks 2013, timestamp 2020-11-14; author/organization fields are blank.
No manufacturer authorship, permission to redistribute, or model-specific
license is established. `LICENSE_HOLD` was added to the local filename only;
downloaded bytes are unchanged. Treat as an inspection candidate and hold
reuse/redistribution pending a rights decision or replacement with a licensed
source. Do not interpret public accessibility as an open-source license.

The final coordinator-requested bounded J3 rights lookup inspected
`williamlin108/Klondike-Connect-4---2026` revision
`d19fceea72d03e0cd79bd23558028166164d9fcb` and addition commit
`c70cc6c77befdebacdc3061c05cff3526f86c6ff`. It has a different exact-name
`PCB/3D/436500215.STEP` (339507 bytes), but GitHub reports no license and
its full tree has no LICENSE/COPYING file. It therefore does not resolve the
rights hold; no additional J3 binary was downloaded. Search stopped.

## Exact checks

- `Get-FileHash .../*.step` produced the SHA256 values above.
- J6/J9 sizes and SHA256 match their upstream raw Git LFS pointers exactly;
  actual geometry was downloaded from GitHub's normal public media endpoint,
  not the 131-byte pointer files.
- `git hash-object --no-filters` for J3 returns
  `a20b566691dee783a758e727876e99f6b102830d`, matching upstream Git API tree.
- All three start `ISO-10303-21;`, end `END-ISO-10303-21;`, declare AP214
  schemas and millimetre length units. J6/J9 contain one
  `MANIFOLD_SOLID_BREP` entity each; J3 contains two. These are format/content
  checks, not successful CAD import or physical fit evidence.
- Canonical board at task start:
  `7561F0D2D5BDDEB650E2F11CBA91835AE45773CA3CCF44D8D584CFF62A8D7828`.
  This worker made no writes to it; concurrent main-owner work is separate.
- `python agent_harness/software/validate_context_memory.py` returned FAIL
  for stale listed sources. Current electrical role/skill, common context,
  role handoff and prior source manifests were refreshed. No hashes/context
  sources were rewritten. Scoped Git status was read before asset writes.

## Fit/origin evidence and remaining uncertainty

No model was imported or associated with PCB-A by this worker.

J9 upstream footprint
`ecad/lib/fort.pretty/Molex_MiniFit-JR-5569-08A2_2x04x4.20mm_Angled.kicad_mod`
attaches the exact STEP at offset/rotation zero and scale one. Its pad rows
have X=0/4.2/8.4/12.6 mm and Y=0/5.5 mm; two 3.0 mm NPTH pegs are at
(0,-7.3) and (12.6,-7.3) mm. This is a useful source alignment reference,
not a check of PCB-A's saved geometry or numbering.

J6 upstream footprint has pads (0,0) and (0,5.5) mm. It attaches the matching
WRL at zero transform; its STEP must still be imported and compared, because
the WRL transform is not proof of STEP orientation. J3 has no demonstrated
PCB-A transform. In all cases qualify actual body, terminal count/positions,
polarity/numbering, peg/flange variant, mounting plane and envelope against
the exact saved footprint; do not infer fit from filenames.

## Native association follow-up

The primary owner subsequently qualified J6/J9 visualization in native KiCad
Footprint Properties: scale1, rotation0, offset0. Underside previews checked two
terminals for J6 and eight terminals plus two locating pegs for J9; tilted views
checked seating. Associated project-local unchanged STEP bytes and retained
the source license declaration. Strict model-only comparison passed before
native promotion to canonical. These observations do not remove supplier
tolerance, electrical/pin-map or sample-fit holds. J3 remains unassociated with
this downloaded candidate and retains the existing broken library link.
See the current batch4 checkpoint for canonical hashes and full verification.

## Unresolved J8 / J10 and bounded searches

J8 90130-1120 and J10 90130-1140: no model bytes retrieved.

- [RS exact J8 listing](https://uk.rs-online.com/web/p/pcb-headers/1671667)
  explicitly requires login to download CAD. No login attempted.
- [RS/TraceParts J8 catalog](https://www.traceparts.com/en/product/rs-group-molex-cgrid-iii-90130-20-way-2-row-straight-pcb-header?CatalogPath=TRACEPARTS%3ATP10016001005005&Product=90-08072022-045122)
  identifies the exact part and STEP format, but no direct public binary
  endpoint was established.
- [DigiKey exact J10 model page](https://www.digikey.com/en/models/760957)
  advertises `90130-1140.stp`; its link points to Molex. The page also presents
  a model-download agreement; local read returned an access challenge. No
  agreement/login/challenge action or download was attempted.
- [Kynix exact J8 listing](https://www.kynix.com/productdetails/6327388/molex/0901301120.html)
  advertises `90130-1120.stp`; local page read returned an access challenge.
  Stopped without bypassing it.
- Public GitHub exact-part repository/commit searches found no J8/J10 model
  addition. The inspected Tinkerforge library has 43650-0229/0329/0429 only;
  these were not substituted for J3. A public code-index search returned
  HTTP429; no retry or access workaround was used.
- Previously failed Molex archive transfers in the sibling source manifests
  were not repeated. No Bourns/TDK/account portal paths were revisited.

Next handoff: native model owner qualifies J6/J9 geometry and persistence, reviews
J3 only with its rights hold visible, and retains J8/J10 as missing. No ERC/DRC,
simulation, hardware readiness or manufacturing acceptance is claimed.
