# PCB-A model completion continuation

## Latest2026-10-21: all remaining component models saved and reopened

User approved original drawing-derived simplified models. Nine WRLs now cover
J8,J10,J3,MOD2,RSH1,K1,K3,K5,L4,U9 and pass emitted-mesh geometry checks.
All assets and associations are now saved on canonical PCB-A after native
model-only editing, independent review, native Save As and explicit canonical
reopen. [Current asset and verification packet](../../../PCB/_3d_search_20261020/provisional/README.md).

Main/working board33DC5E0D...4A03B43; settings remain175946CE...4C70A1.
Strict non-model preservation passes211footprints against batch5-baseline.
Only the ten listed model entries changed, with identity transforms, all visible.
Fresh audit:191modeled footprints,192available entries, zero broken links;
only TP1-TP20 intentionally bodyless. J8's initial native preview caught
compressed terminal translations; all generated models were flattened into
absolute IndexedFaceSet vertices/2.54 with no Transform nodes. Offline tests
pass, followed by native body/pin/seating previews within the limitations in the
packet. The canonical full3D Viewer renders the models and is left open.
No unsafe model IPC call or blanket library refresh was used. Fresh saved-file
canonical DRC remains624findings(474unconnected,146rule/library,4parity).
Independent read-only preservation review:GO for model metadata only.
RSH1 sense-land review, relay drilling/seating, connector mapping/sample-fit,
converter thermal/rating and all prior engineering HOLDs remain open. MOD1
still shows interface headers only, F1 the external-fuse-loop header only.
This is visualization completion, not electrical/layout/fabrication completion.

## Historical search-only follow-up: remaining ten bodies not yet populated

2026-10-20 user requested a thorough J8/J10 search and all other missing bodies.
Current audit confirms all ten are real saved footprints, not omitted parts.
No board/project/model associations changed in this follow-up; canonical remains
`B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
Exact modern Molex model URLs were resolved, but transfers timed out. Panasonic
exact public listings show only2D; original K1/ACP331 DXFs acquired. A real
CSS4J L500 STEP was recovered but is a different-height, restricted-reference
variant, not an accepted RSH1 model. Manufacturer L4 STEP download was refused;
MOD2/U9 exact models remain unacquired. No silent similar-part substitutions.
See `PCB/_3d_search_20261020/README.md` and linked manifests for sources/checks.
User was offered explicitly labelled dimensioned provisional models as fallback;
approval pending at record time. Existing accepted batch4 below remains current
saved native work; this search does not claim additional populated parts.

## Historical accepted batch4: connector interfaces and MOD3 saved to canonical

2026-10-20: native Footprint Properties edits on the isolated working board,
Konnect save, strict model-only comparison, then native Save Board File As to
canonical. Explicit native reopen and typed IPC identify the canonical document
in KiCad10.0.6. The canonical 3D Viewer renders all newly associated bodies and
is left open. No library refresh, footprint/pad/net/UUID/placement/routing/outline,
schematic or project-settings changes were made.

| Ref | Model | Rotation XYZ | Offset XYZ mm |
| --- | --- | --- | --- |
| J6 | `Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical.step` | 0,0,0 | 0,0,0 |
| J9 | `MiniFit-JR-5569-08A2_2.step` | 0,0,0 | 0,0,0 |
| J2, F1 | `Phoenix_1720796.stp` | 0,0,0 | -3.81,-27.34,0 |
| MOD1 first header | `Phoenix_1720796.stp` | 0,0,0 | -3.81,-27.34,0 |
| MOD1 second header | `Phoenix_1720796.stp` | 0,0,0 | 30.19,-27.34,0 |
| MOD3 | `IC_TPSM63610RDFR_B3QFN22.STEP` | 0,0,0 | 0,0,0 |

All scales1, visible, project-local `${KIPRJMOD}/3dmodels/...` links.
Six footprint entries changed, seven model entries added/replaced. Native
J6/J9 underside previews checked terminal/peg alignment and tilted seating;
Phoenix previews checked six legs and flange holes, retaining the existing
current-revision/sample-fit hold (2012 footprint versus2022 model). MOD3 top,
side and tilted previews checked body orientation, seating and terminal-row
visual fit only. Its independent pin1/thermal-land and exact tolerance/drawing
qualification remain open; no electrical correctness is inferred from rendering.

F1 is the PCB external-fuse-loop header, NOT the offboard fuseholder. MOD1
shows two interface headers34mm apart, NOT the external regulator/heatsink,
cable mates or mounting/support hardware. J4's prior MAP_HOLD remains intact.

Provenance, hashes and rights are retained under
`PCB/_3d_completion_20261020/{remaining-connectors,phoenix-assets,remaining-converters}/SOURCE_MANIFEST.md`.
J6/J9 source CERN OHL1.2 declaration is beside local models. MOD3 is from TI's
official EVM archive with original evaluation notice retained; unrestricted
redistribution is not asserted. No unlicensed J3 candidate was associated.

Canonical and working PCB SHA256:
`B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
Project unchanged:
`175946CEE2766E70EF303F45D4C10BFAD01FA0AF601677E4288F455A4A4C70A1`.
`batch4-baseline/` preserves board/project before this batch (PCB7561F0D2...).

Checks actually run:

- Strict `node PCB/_3d_models_20261020/verify-model-only.cjs` from batch4-baseline
  to working, then canonical: PASS, non-model content identical,211 footprints.
  No `--allow-d7` exception. Working and canonical bytes match.
- Fresh `node PCB/audit-3d-models.cjs --details`:182 footprints associated,
  181 with available files,1 broken link(J3),9 non-test-point unassociated,
  20 intentionally bodyless test-point pads. This is association/file availability,
  not181 exact supplier-qualified physical parts.
- Saved-file `konnect.run_drc`, no live sync/refill:624 findings unchanged,
  474unconnected,146rule/library,4parity;474errors/150warnings.
  Report:`PCB/_3d_completion_20261020/batch4-drc.json`. Not a clean DRC.
- Canonical file hashes and four new local STEP asset hashes checked after
  promotion. Reopened canonical typed IPC and native 3D rendering inspected.
- No simulation or hardware validation. Context-memory validator previously
  FAILed on stale recorded source snapshots; no context hash rebasing performed.

Connector closeout: J1,J2,J4,J6,J9 have available models. J3 retains a broken
old library link because the acquired exact-name candidate has no established
applicable license. J8(90130-1120) and J10(90130-1140) have no acquired model.
The additional bounded supplier/public-repository search yielded no usable
replacement; see `signal-connectors-final/SOURCE_MANIFEST.md`. No similar-part
substitution, portal login, consent or access challenge bypass was attempted.

Remaining full package gaps10: J3,J8,J10,L4,RSH1,U9,MOD2,K1,K3,K5.
Next: obtain accessible rights-qualified exact signal-connector files, or
separately scope clearly marked dimensioned envelope models. Keep missing
regulator assembly and offboard/mating hardware envelopes explicit. Existing
electrical/sample-fit/thermal/fabrication holds remain unchanged.

## Historical accepted batch3: six broken model links repaired and saved to canonical

2026-10-20 continuation: repaired RSH2/RSH3/RSH4, U12, J1 and J4 using
native Footprint Properties on the isolated working copy. Saved with Konnect,
verified, then promoted with native Save Board File As and explicitly reopened
the canonical board. Fresh typed IPC confirms the canonical project/document.
All changes are footprint model entries only; no library refresh or electrical,
pad, UUID, placement, routing, outline, schematic or project-settings change.

| References | Local model | Native dialog rotation XYZ (degrees) | Offset XYZ (mm) |
| --- | --- | --- | --- |
| RSH2/RSH3/RSH4 | `Vishay_WSK2512_5m_to_200m.stp` | 0,0,0 | 0,0,0 |
| U12 | `Vishay_SSOP-4.STEP` | -90,0,-90 | 0,0,0 |
| J1 battery input | `XT60PW-M.step` | 90,0,0 | 3.6,6,0 |
| J4 Orin power output | `XT30PW-M.step` | 90,0,0 | -2.5,10,0 |

All scales1, all links `${KIPRJMOD}/3dmodels/...`; original model bytes retained
in both working and canonical model directories. KiCad serializes the inverse
rotation signs: U12 saved XYZ90,0,90; J1/J4 saved XYZ-90,0,0. These are NOT
extra rotations to apply. Native previews inspected from top and tilted/below
for terminal/support alignment and seating. This is model visualization/fit
evidence, not exact supplier tolerance, enclosure clearance or electrical approval.
J4 retains its existing `MAP_HOLD`/legacy-variant/polarity qualification hold.
J4 is the Orin connector, NOT the arm connector; an earlier progress message
misidentified its function. No pad/net changes were made to resolve that hold.

Sources: manufacturer Vishay WSK2512 0.005-0.2ohm variant and SSOP-4 archives,
retained under `PCB/_3d_completion_20261020/vishay-assets/`; the range covers
the selected 5mohm and 10mohm shunts. J1/J4 are exact-name candidates from the
pinned mjbots/moteus revision, not proven AMASS-authored models; attribution,
license, hashes and sourcing limits are in
`PCB/_3d_completion_20261020/connector-assets/SOURCE_MANIFEST.md`.
The repository license was retained beside the local connector models.

Verified canonical and working PCB SHA256:
`7561F0D2D5BDDEB650E2F11CBA91835AE45773CA3CCF44D8D584CFF62A8D7828`.
Project unchanged:
`175946CEE2766E70EF303F45D4C10BFAD01FA0AF601677E4288F455A4A4C70A1`.
`batch3-baseline/` retains the pre-batch 02419317 board/project. Earlier backups
remain intact; native Save As replaced only the authorized canonical PCB.

Checks:

- `node PCB/_3d_models_20261020/verify-model-only.cjs PCB/_3d_completion_20261020/batch3-baseline/AMR_Power_Safety_A.kicad_pcb PCB/_3d_completion_20261020/working/AMR_Power_Safety_A.kicad_pcb`: PASS, non-model content identical,211 footprints.
- Same comparator targeting canonical: PASS; canonical/working bytes identical.
- Saved-model readback confirms all six paths/transforms above.
- `node PCB/audit-3d-models.cjs --board PCB/_3d_completion_20261020/working/AMR_Power_Safety_A.kicad_pcb`: 211 footprints,178 associations,175 available files,3 broken links.
- Fresh canonical `node PCB/audit-3d-models.cjs --details` gives the same
  175 available/3 broken/13 non-test-point unassociated result. Reopened native
  3D Viewer and visually confirmed the two yellow connectors, three shunts and
  U12 are rendered on the saved board; viewer left open for Kartik.
- Canonical saved-file `konnect.run_drc`, no live sync/refill:624 total,
  474 unconnected,146 design-rule/library findings,4 parity,474 errors/150 warnings.
  Unchanged baseline; report `PCB/_3d_completion_20261020/batch3-drc.json`.
  NOT a clean DRC or manufacturing readiness; no simulation/hardware tests.

Remaining package gaps16 (bare test-point pads20 intentionally have no bodies):

- No association13: L4,RSH1,F1,MOD1,U9,MOD2,MOD3,J8,J10,K3,K5,K1,J2.
- Broken links3: J3,J6,J9. Exact Molex transfers unresolved; do not repeatedly
  retry the timed-out source routes or substitute a similar connector silently.

Native UI lesson: double-click on a signed numeric field can select only the
digits, leaving its minus sign. Use Ctrl+A and verify the complete signed value.
Hover-based E can open the footprint under the cursor rather than the IPC-selected
one; verify the reference in the General tab before editing the 3D tab.
Quarantined IPC model writers remain quarantined.

Next: qualify the remaining exact supplier models through normal authorized
downloads, or separately scope dimensioned envelope models for custom assemblies.
Do not count files merely associated as physically qualified packages.

## Historical accepted batch: 18 more standard packages saved to canonical

2026-10-20: added C52-C64 (13 capacitors) and R91-R95 (5 resistors) through
native Footprint Properties / 3D Models. Previewed each before accepting;
scale1, rotation0, offset0. Generic KiCad package visualization, NOT exact-MPN
body-height or enclosure-clearance qualification. No footprint/library refresh.

Portable assets in canonical and working `3dmodels/`: C1210, C0805, R0805,
radialD10/P5 and radialD8/P3.5 (plus pre-existing R0603). Files exist for all
18 new associations; radial negative stripes agree with the footprint side.

Canonical PCB and working PCB now have identical SHA256:
`024193175BD25FF36D7390F7F97B2FBAA80B3B15120933BF528438B9EA46D674`.
Project file remains unchanged:
`175946CEE2766E70EF303F45D4C10BFAD01FA0AF601677E4288F455A4A4C70A1`.
`batch2-baseline/` retains the pre-batch 4a403c99 board and project;
`prepromotion-batch2/` retains canonical immediately before the final transfer.
Older `prepromotion/` remains intact.

Verification performed:

- `node PCB/_3d_models_20261020/verify-model-only.cjs PCB/_3d_completion_20261020/batch2-baseline/AMR_Power_Safety_A.kicad_pcb PCB/_3d_completion_20261020/working/AMR_Power_Safety_A.kicad_pcb`: PASS, all non-model parsed content identical,211 footprints.
- Same comparator against canonical after native Save Board File As: PASS.
- Saved-file `konnect.run_drc`, no refill/live sync:624 total,474 unconnected,
  146 design-rule/library findings,4 parity;474 errors/150warnings. Same baseline,
  NOT a clean DRC or manufacturing readiness. Report:`PCB/_3d_completion_20261020/batch2-drc.json`.
- `node --check PCB/audit-3d-models.cjs`: PASS. Read-only audit now accepts
  `--board PATH` so candidate and canonical are checked independently.
- Canonical reopened via native Open Board File; fresh typed IPC now confirms
  canonical project/document, not the working-copy identity. 3D viewer opened.

Canonical audit:211 footprints,178 associations,169 with available files,
20 bare test points intentionally without bodies. Remaining22 package gaps:

- No association(13):L4,RSH1,F1,MOD1,U9,MOD2,MOD3,J8,J10,K3,K5,K1,J2.
- Missing linked file(9):RSH2,RSH3,RSH4,J1,J3,J4,J6,J9,U12.

Do not describe all178 associations as loaded models. Existing available files
are not all exact supplier-geometry qualifications. No vertical XT60 substitute,
unrelated relay, or arbitrary module body accepted for visual completeness.

Bounded specialist sourcing made no CAD writes; reviewed its manifest:
`PCB/_3d_completion_20261020/sourced-assets/SOURCE_MANIFEST.md`.
Exact/family supplier routes found, but no binary retrieved: Bourns403;
TDK access denied; TI/relay portals require their normal authorized account
workflow; some legacy Molex sources unproven/timed out. No bypass/login changes.

Native UI lessons for next continuation:

- Exact selection through `mutate_editor_selection` with the typed editor's
  BACKSLASH project/document identity works; clear before add and check readback.
- Screenshot array order is NOT stable. Identify the properties dialog by its
  observed bounds(860x705 in this session), never hard-code screenshot index1.
- New-dialog screenshots can be transient black/old frames; refresh before
  acting. Native input operations should be separated across calls, especially
  `type_text` followed by Tab: combined calls intermittently pasted old clipboard
  text. Inspect the filename then commit in a separate call; correct before OK.
- Native Save As changed subsequent Ctrl-S target although IPC retained old
  working identity until an explicit reopen. Verify actual file hashes and
  reopen canonical; IPC project identity alone is not save-destination proof.
- Quarantined IPC model writers remain quarantined; no metadata/pad rewrite.

Next: obtain remaining exact supplier assets normally or separately authorize
dimensioned envelope models; qualify terminal positions/origin/orientation and
height before association. This model task made no electrical/layout changes.

## Historical accepted increment: C50 and C51 saved to canonical

Native properties used on working copy, explicitly targeting screenshot1 for
dialogs on a different monitor. This explains why parent-window coordinates
were unreliable. C51 added `${KIPRJMOD}/3dmodels/C_1210_3225Metric.step`;
C50 added `${KIPRJMOD}/3dmodels/CP_Radial_D10.0mm_P5.00mm.step`.
Unit scales1, rotations/offsets0; both previews inspected. C50 is generic stock
visualization, not a qualified exact-MPN height envelope.

Native saved working board passed `verify-model-only.cjs` against canonical:
all non-model parsed content identical,211footprints. Native Save Board File As
to the exact canonical path, inspected replacement prompt, then accepted.
Canonical and working bytes SHA256
4a403c99c6a66a9e38741ce456575703758977b3878244e81dd9bb2b7724b6df.
Post-transfer comparator against `prepromotion/` passes. Project file unchanged
SHA256175946cee2766e70ef303f45d4c10bfad01fa0af601677e4288f455a4a4c70a1.
Original PCB/project backup retained in `PCB/_3d_completion_20261020/prepromotion/`.
IPC still lists WORKING copy after native Save As; it is NOT canonical-reopen
evidence. Saved canonical content independently verified, reopen pending.

Only two new associations completed here. All remaining missing/broken models
remain pending. A local XL4016 module STEP exists under
`CAD/4 Boughtouts/xh-m401-buck-converter/`, but its relationship to the MOD1
interface footprint and mechanical support has NOT been qualified; do not
associate it as an exact assembled envelope. Exact XT60E1 file likewise is not
XT60PW. No unsafe IPC model writer or library refresh used.

Historical continuation notes below describe prior states, not this increment.

User authorized native KiCad model edits on a backed-up copy, model-only
preservation checks, and transfer of a verified result. No approval for other
board changes or blanket library refresh.

Current status: audit and asset preparation completed; model associations NOT
changed. Canonical board remains SHA256
ea0f478842da280cbe42185459d1cc2fe4ca12738ca658a734fa5dbe76a82a62.

Saved-board audit `node PCB/audit-3d-models.cjs`: 211 footprints,158 with model
associations,53 without (including20 bare test points needing no body model).
Nine associated models point to missing files at the standard KiCad9 path:
RSH2,RSH3,RSH4,J1,J3,J4,J6,J9,U12. Path existence is not geometry validation.
Read-only source parser used because exported queries do not cover complete
saved model/path inventory. Some late-added passives have no model block.

Dependency copy prepared at `PCB/_3d_completion_20261020/working/`; copied board
hash matches canonical. No saved candidate changes or promotion occurred.
Native KiCad10 editor8588520 is in Open Board File dialog; file selection not
completed. Accessibility focus/index behavior is unreliable (settable filename
reported by tree but set_value refused; coordinate focus landed in search).
Stop that input path rather than typing paths into unverified focus.

Five stock STEP models copied with source/destination hash checks into
`PCB/_3d_completion_20261020/verified-stock-assets/`: R0805,C0805,C1210 and
radial capacitorsD8/P3.5,D10/P5. All generic package visualizations, not exact
supplier envelope qualifications. Existing canonical assets include R0603.

TDK MOD2 official i1c_000_001.stp download attempted; website returns Access
Denied even on allowed network. No model downloaded or geometry accepted.
MOD1 is an interface footprint, not a verified complete XL4016 mechanical
assembly; do not substitute an arbitrary online module model.

Next: recover native file dialog using a reliable observed filename control,
open working copy, add standard models through native properties, save and run
`PCB/_3d_models_20261020/verify-model-only.cjs` against canonical. No unsafe IPC
model writer, no blanket library refresh. Research exact missing large models
and check origin/orientation before assigning. Canonical transfer only after
full non-model preservation and visual checks.

## Later continuation: working copy opened, input blocked

Launching pcbnew with the explicit copy path outside the restricted execution
environment succeeded. Konnect open_project confirmed exactly one board open,
at the working-copy path, and native title AMR_Power_Safety_A. No promotion.
Subsequent native automation activation brought the editor forward, but Ctrl-F
and an observed Edit-menu click produced no control change. Stop this input
path; do not infer a successful model edit. Possible privilege/input mismatch
is unconfirmed. No model association was changed or saved.

Exact official KiCad GitLab XT60PW model fetch returned404; no file retained.
Do not substitute the installed vertical XT60 model for the horizontal XT60PW
footprint. Five prepared standard assets remain available. Remaining work is
still pending, not completed by opening the editor.
