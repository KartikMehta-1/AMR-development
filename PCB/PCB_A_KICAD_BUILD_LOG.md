# PCB-A KiCad Build Log

Status: Source-verified schematic and initial native PCB staging; unrouted, physical qualification open, not fabrication-ready  
Last updated: 2026-11-02  
Board: PCB-A - Power, Safety, and Monitoring  
KiCad source version: schematic9.x; main PCB saved/reopened with10.0.6; whole-project and fabrication qualification pending

## 2026-11-02: J8/J10 right-angle connector migration saved

Replaced the vertical IDC headers with CONNFLY DS1013-20RSIB-B-0 and
DS1013-40RSIB-B-0. New custom horizontal footprints keep all60 pad records
including UUIDs and nets; mouths point outward at retained180-degree anchors.
Schematic MPN/assembly/status fields, visible Sheet07 note and provisional
drawing-derived KEYTOP models updated. Verified75-file backup preceded edits.

Approved native F8/Save a Copy completed on a working copy before promotion;
main board now SHA25679e98ac9780cac128001069712f05c6b9ae210c8316c1a67823174298e22687f.
All221poses, footprint/pad/unit identities, unrelated content and main project
settings preserved. Native undo regenerated114property UUIDs across28refs;
independent review accepted only this direct-property UUID exception, with all
6219UUIDs unique and no retired-property references. TP1-20 position exclusions
restored after F8's default field sync removed them; no BOM/DNP flag change.

Full149-net schematic graph unchanged; rootERC0/0. Changed sheet/note visually
reviewed. Native copper refill removed88stale geometry errors; DRC now
455unconnected records,148geometry/library warnings and4optional parity
warnings. Exact-record comparison found zero added findings. Harness/key,
seating, cablecurrent and physical clearance remain HOLD; board is unrouted.
[Task completion evidence](_connector_right_angle_20261102/status.md).

## 2026-11-01: Connector/fuse standardization complete; user placement resumes

Latest user placement backed up (62files). Approved native F8 replaced J3/J4
with Wurth691137710002, matching J6; J2 retains691218410002. Source fields,
609logicalpinnets and all223poses/UUIDs/unit maps/attributes verified, including
restoredTP1-20 position exclusions. Arm now converter->F5->K5->RSH2->output;
drive unchanged. Root ERC0/0; changed schematic renders and independent reviews
PASS. Zone definitions/keepouts/settings and project class sizes preserved;
native refill removed stale positive-pad/ground-clearance and J4thermal errors.
Finalsavedsha31b34c96c3e654da0a696db4c812e532c3e1aa7875f88f0311ebfd51e06ddcc5.
DRC462unconnected,152geometry/library warnings and4knownunassignedparity
placeholders. Two newJ3silk/edge warnings remain: retainedanchor puts body1mm
outside top edge; user to correct placement/reference before routing.
[Completed transfer evidence](_connector_arm_standardization_20261101/status.md).
This supersedes earlier pending-transfer headlines for J2/J6/MOD1/J3/J4.

## 2026-11-01: Fixed-terminal schematic/library migration; historical pending checkpoint

User authorized simpler fixed terminals where suitable and confirmed editors
saved/closed.65-file hash-verified backup preserved. Independent selection:
J2 -> Wurth69121841000230A catalogclass7.62mm; J6 ->6911377100025mm;
MOD1 ->TWO691137710002 blocks preserving1IN+/2IN-/3OUT+/4OUT-.
F1/J1/J3/J4/J8/J9/J10 and all protection/current settings retained.

Konnect created project-local footprints, updated canonical06/07 fields, and
replaced three Sheet06 notes (including an obsolete Orin boost description).
Canonical exported graph PASS223parts149nets/everypin unchanged; ERC0/0.
No misleading old3D model is assigned to the new footprints. New terminal3D
models and exact REES52 mounting geometry remain pending.

Konnect PCB dry-run refused exactly three changed footprint IDs; no board
mutation. Current task-scoped native F8 exception requested. Source assignment
does not mean board artwork transfer is complete. Native board remains223parts
and original03a68464...5d4e hash; placement/routing untouched.
Detailed actual checkpoint: [_terminal_simplification_20261101/status.md](_terminal_simplification_20261101/status.md).

## 2026-10-31: Canonical PCB synchronized; manual placement can resume

Native F8 migration was explicitly approved after Konnect safely refused the
footprint/identity changes. A65-file hash-verified backup and qualified disposable
trial preceded the canonical update. Canonical preview action multiset matched
the trial. Saved canonical PCB SHA256:
03a684642e35616a4600c1dea4e61fc23c63238312f1b4aea1aa4e27d1658d4e.

-16physical footprints added;8obsolete parts removed;11footprint assignments
replaced. Final inventory223:219schematic parts plusH1-H4.
-609pin/net mappings, populated part fields, values, library IDs and symbol paths
match the saved schematic. Fresh Konnect sync dry run returns noop/zero conflicts.
-207retained poses and196non-replaced native geometry/model/artwork/attribute/unit
maps preserved. H1-H4,200x200outline, four-layer setup and keepouts unchanged.
-TP1-TP20 placement-file exclusions restored after native F8 source-default sync.
Native preview DNP warnings were confirmed artifacts; no saved populated partDNP.
-OnlyPCBchanged among65native/dependency baseline files; schematic, project and
libraries unchanged. Independent canonical acceptance is recorded below.

Saved-file DRC is not clean:511errors/146warnings, including495unconnected entries,
staging overlaps from larger replacement footprints and four known unassigned
placeholders K2,RPRE1,J7,J11. No routed tracks/vias added. Existing placement,
thermal/current and mechanical qualifications remain open. All11replacement
footprints omit old, now-misleading3D models; replacement3D assets remain pending.
Non-replaced models retained. Canonical PCB editor left open for manual work.

Evidence: [_pcb_sync_20261031/status.md](_pcb_sync_20261031/status.md),
[independent acceptance](_pcb_sync_20261031/review-canonical.md),
canonical-verification.json,canonical-drc.json and immutablebackup.
Next: manual mechanical/connector anchoring and block placement, resolving
staging overlaps; critical-loop/Kelvin review before routing. No fabrication release.

## 2026-10-31: D6 / D9 LED part fields completed

Selected Lite-On LTST-C170KGKT for both green local power-present indicators.
Manufacturer cathode/package drawing and generic0805 land fit reviewed; retained
the existing footprint and resistors. Calculated nominal current3.82mA drive,
3.67mA arm; low-current visibility and final reflow/thermal qualification open.
Konnect saved both MPN fields, Manufacturer and Datasheet on D6/D9, following a
65-file verified backup with editors closed. Fresh BOM readback and exported
netlist comparison pass:223references/149unchangednets; ERC0errors/0warnings.
Only drive/arm sheet metadata changed; PCB and all other native files unchanged.
Native KiCad PDF verifies arm symbols; Konnect PNG has a pre-existing rasterizer
omission, also present in the byte-identical backup render. See
[_led_selection_20261031/selection-review.md](_led_selection_20261031/selection-review.md).
This closes the two LED MPN-selection items below. Next is reviewed schematic
to PCB reconciliation, then placement; existing physical/release holds remain.

## 2026-10-31: Sheet08 MPN fields completed

Current checkpoint supersedes the earlier migration-preparation status below:
the saved schematic contains the user-completed Orin direct-feed circuit.
With editors closed, Konnect populated both MPN fields and Manufacturer for
U14,D15,D16,C85,R112,R113,R114,R115; R115 now identifies Vishay.
A65-file hash-verified project backup precedes the edit. Independent exported
BOM/netlist checks confirm all eight field pairs,223references and149unchanged
net memberships; values, footprints, symbol identities and hierarchy paths are
unchanged. Only08_orin_converter.kicad_sch changed among the65project files.
Root ERC reports0errors/0warnings. Sheet08 render inspected; added procurement
fields do not clutter the drawing. No PCB synchronization or placement changes.
Evidence: [_mpn_fields_20261031/verification.json](_mpn_fields_20261031/verification.json),
after-bom.csv,erc.json,sheet08-after.png and backup in the same folder.
D6/D9 LED MPN/polarity/land verification remains pending, followed by the
reviewed schematic-to-PCB update and preservation checks. Physical ratings,
startup/thermal and manufacturing qualification remain open.

## 2026-10-31: Orin carrier identified; manual direct-feed migration prepared

Kartik identified the Waveshare JETSON-ORIN-IO-BASE family carrier from the
ThinkRobotics listing. Its published9–19V input permits developing a protected
battery-fed alternative to the provisional19V boost. This is a design decision,
not qualification of its input-current capacity or motor-related transients.

The working schematic still contains the previously integrated LM51551 boost
and TPS26630 protection; no direct-feed replacement has been applied to it or
the main PCB. Kartik requested manual steps. The complete recipe and supporting
TPS259824LNRGER/RGE0024M library assets are under
[_orin_direct_feed_20261031](_orin_direct_feed_20261031/manual-replacement-guide.md).
The recipe accounts for all47 existing sheet08 parts: retain9, retire38, add3,
giving12 physical parts. Parent checked exact existing F6/RSH3/J4 connections.
Full circuit ERC/readability checks apply after Kartik performs the edits.

Proposed182ohm current setting is nominal8.13A; F6=10A remains a coordination
candidate. Preserve RSH3/U7 monitoring, common return and graceful power-button
interface. Carrier current, startup/thermal/transient limits and90W transient
reserve remain open. Library source/physical-map checks do not establish board
fabrication or energizing readiness.

## 2026-10-30: Authorized cost migration in progress

- User saved/closed KiCad and authorized schematic/library/footprint changes
  through to placement preparation. Dependency-complete76file baseline copied
  and SHA256 verified; initial native root ERC0errors/0warnings.
- Supplier fields updated for unchanged INA226AIDGSR U1/U2/U7/U8 and TI
  LM2596SX-5.0/NOPB U3. F2–F9 select economical Littelfuse0287 ATOF elements
  and Keystone3557-2 holders, with all provisional ampere values unchanged.
  Independent exported graph comparison preserves215refs/146net memberships.
- TPS56837RPAR USB and LM51551DSSR/TPS26630RGER Orin circuits have complete
  reviewed recipes; native converter replacement is being built on a disposable
  copy. Do not count recipes/custom assets as completed canonical circuits.
- Tool-field corruption on Sheet01 and dependent duplicate placement on
  Sheet09 were rolled back individually to byte-identical verified backups.
  Latest root ERC `recovered-09-erc.json` passes0/0. Failed-state evidence and
  quarantined operations recorded in the implementation plan. Existing saved
  fuse/supplier work retained. Canonical PCB transfer remains pending.
- Main board now has the user's200x200outline, four70/35/35/70um copper
  layers and H1–H4; staged/outside parts are intentional user placement state.
  Preserve these during later PCB transfer. Older outline/DRC counts below
  are historical and must not substitute for a fresh final PCB check.
- Carrier remains unidentified: supplied900-13767-0000-000/SBC1053-16GB,
  WVSH0405 and WVSH0357 identify the Orin module/fan/NIC. Retain provisional
  19V; protected-output lower corner~67W does not close75W delivery target.
  Full quantity1 converter cost exceeds earlier optimistic stage allowances;
  exact cheap precision resistor substitutions are being selected.
- [Controlled plan and acceptance gates](../docs/superpowers/plans/2026-10-30-pcb-a-cost-migration.md),
  [native checkpoint](_cost_migration_20261030/native-progress.md),
  [reviewed circuits](_cost_migration_20261030/converter-design.md),
  [cost screen](_cost_migration_20261030/converter-cost-screen.md).

No routing, manufacturing release, purchase or power-up. Existing safety and
unknown-carrier/thermal/inrush/OV qualification holds remain.

## 2026-10-21: Remaining3D model associations saved and reopened

- Generated9 original drawing-derived WRLs for10remaining package bodies:
  J8,J10,J3,MOD2,RSH1,K1,K3,K5,L4,U9. User approved simplified models; no
  restricted supplier/reference geometry was reused.
- Native J8 preview exposed nested-transform translation compression. Revised
  flat meshes have independent emitted-file pitch/dimension checks:PASS.
  All9assets match working/canonical model copies bySHA256.
- Native dialog recovered; all ten model-only associations accepted on working,
  independently reviewed, saved via native Save As to canonical and explicitly
  reopened there in KiCad10.0.6. Canonical3D Viewer renders the bodies.
- Canonical/working PCB SHA25633DC5E0D...4A03B43; project175946CE...4C70A1
  unchanged. Strict full non-model preservation against batch5baseline:PASS,
  211footprints. Only ten model entries changed; no pad/net/pose/routing edits.
- Fresh canonical audit:191modeled footprints,192available entries, zero broken
  links; only20bare test points intentionally bodyless. Fresh saved-file DRC
  remains624findings(474unconnected,146rule/library,4parity). Not fab-ready.
- Independent read-only review:GO for model metadata only. No unsafe model
  IPC update or blanket library refresh. MOD1 remains two headers only;
  F1 remains the external-fuse-loop header, not the offboard fuseholder.
- RSH1 sense feet deliberately omitted: draft sense-land registration requires
  separate electrical review. Existing electrical/mechanical/rating holds remain.
- [Asset filenames, sources, checks and native-preview limitations](_3d_search_20261020/provisional/README.md).

## 2026-10-20: Additional connector 3D models saved and reopened

- Subsequent thorough remaining-model search made no native changes. Exact
  Molex ZIP leads resolved but transfers failed; exact Panasonic2D drawings
  acquired; recovered CSS4J STEP is a different-height variant and not accepted.
  [Full search/ten remaining body gaps](_3d_search_20261020/README.md).
- Added/repaired J6,J9,J2,F1 and MOD1's two connector-header bodies; also added
  manufacturer-distributed MOD3 model. Native model-only edits on a backed-up
  isolated copy, strict preservation comparison, native Save As and canonical
  reopen verified. No electrical, placement, pad, routing or project-setting edits.
- Main board SHA256 `B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
  211footprints;181 with available models,1broken(J3),9unassociated packages,
  plus20 intentionally bodyless test points. MOD1 headers do not model its
  external converter; F1 header does not model the external fuseholder.
- Connector models present:J1,J2,J4,J6,J9. Still missing:J3 rights-qualified
  replacement,J8/J10 downloadable exact models. No similar parts substituted.
  Existing supplier/pin-map/sample-fit holds remain;3D visualization is not
  fabrication qualification. Canonical 3D Viewer opened for user inspection.
- Saved-file DRC remains624findings(474unconnected,146rule/library,4parity).
  Board is still unrouted and not fabrication-ready.
- [Full model provenance, transforms and validation](../docs/agentic/work/pcb-a-3d-completion-20261020.md).

## 2026-10-20: Netclass grouping saved; power sizing still pending

- User selected PCB Power fabrication/assembly, retained4layers and accepted
  <=200 x 200 mm assembly-board constraint. Existing240 x 180 outline unchanged;
  resizing/repacking and panel acceptance remain separate work.
- Added16purpose classes plus untouched Default,117exact assignments,27NC nets
  left Default. All new dimensions retain0.20mm width/clearance,0.60/0.30mm via
  placeholders; UNSIZED names identify unqualified power/return/switch classes.
- Saved readback/preservation PASS; only project net_settings changed. Board hash
  remains ea0f4788...76a82a62. Native saved DRC unchanged624 (474unrouted,
  146librarywarnings,4reserved parity). User should reopen project to see classes.
- [Full assignments](PCB_A_NETCLASS_ASSIGNMENTS.md) and
  [task evidence](../docs/agentic/work/pcb-a-netclasses-20261020.md).

## 2026-10-20: Native recovery and first 3D model

- Recovered R90 unit/pin metadata after unsafe model-only IPC update. Native
  recovery on isolated copy retained current D7 pose 175.5,95 mm and added R90's
  project-local STEP model; visual alignment inspected in native preview.
- Canonical board-only promotion SHA256 `ea0f478842da280cbe42185459d1cc2fe4ca12738ca658a734fa5dbe76a82a62`.
  Complete parsed comparison preserves all non-model nodes except explicit D7
  pose; 211 footprints. Other missing models remain pending; do not use unsafe
  placed-model IPC writer. No electrical/routing/fabrication progress implied.
- [Recovery evidence and remaining work](../docs/agentic/work/pcb-a-3d-models-20261020.md).

## 2026-10-19: Converter and first power-branch placements saved on canonical

- U4/sensing and all23Orin/USB converter/support footprints placed inside the
  outline; later F6/F8/RSH3/J4 branch improvements saved and reopened on main.
- Main SHA256 `9f70c6906a63d69c990b53716a093a3d6cd22bcd0f275447109d936b8943477a`.
  Native board-only promotion, exact byte match, canonical IPC identity and
  targeted live readback verified. Dependency-complete backups retained.
- Independent branch preservation GO: other207footprints and boardroot exact;
  all211FP/638pads/6505uniqueUUIDs preserved except allowed poses/native angles.
- Corrected saved-file DRC624baseline:474unrouted,146librarywarnings,4reserved
  parity. Rendered branch close-view inspected; placement score70/no hardfails.
  No routing, current/thermal qualification, fabrication or hardware readiness.
- Next complete U9 local support/RSH4/J6 and shunt-monitor placement. See
  [current task](../docs/agentic/work/pcb-a-powerbranch-placement-20261019.md).
  Earlier dated current-status claims below are historical.

## 2026-10-18: Native placement accepted; interrupted closeout reconciled

- The seven-part U3 power-core placement was saved on canonical and received
  final independent GO in this conversation. Board7e632e0e...7d64 and reopened
  snapshot28a7415e...f93ba remain current by fresh hash check.211/638coverage,
  204held footprints and full native unit/model/attribute/graphic preservation.
- DRC624,191nonTPpositions and rendered comparison are accepted recorded evidence,
  not newly rerun checks here.474unrouted/23outside-outline parts remain open.
- Physical Escape stopped UI after verification; normal closure and final
  post-close .prl/settings accounting remain pending. No native edit in this
  role/harness maintenance. The blocked section below is historical.
- Next electrical placement proposal: U4,C16,C17,R30,R31,C19,TP9,TP13; then
  remaining logic/input/protection and full Orin/USB blocks. No new poses frozen.
- Persistent task-agent/role-knowledge policy and source-only
  [operating checklist](../agent_harness/pcb_design/README.md) now capture
  the preservation, readability, evidence-reuse and recovery lessons. Full
  general-purpose PCB evidence CLI remains a separate pending implementation.

## 2026-10-17: Historical first placement trial; promotion was blocked

- Verified35current native files/dependencies into fresh backup/copy. Main
  remainsA66a48...ca77,211footprints/638pads/144boardnets; no canonical CAD edit.
- Added `PCB_A_ROUTING_CONSTRAINTS.md`: functional floorplan, per-branch paths,
  deliberate return/Kelvin/switching-loop requirements and incomplete sizing
  inputs. Existing0.2mmDefault is not a power rating; no rules/copper changed.
- Electrical specialist proposed seven U3 power-core poses; primary alone used
  MCP on COPY. Initial three silk findings were corrected by a second bounded
  pose batch, including keeping C15's reference outside C14's installed body.
- Refined copy saved/closed/reopened. Exact actual inventory and all638pad
  UUIDs/nets/drills/layers/local copper and rigid transforms pass; all local
  graphics pass keyed by UUID,204held footprints unchanged. Native DRC returns
  to624baseline(474unrouted,146library,4intentionalreservations), no new silk or
  physical violations. Bounded close-view PASS. Global score30/hard_fail still
  reflects23outside-outline staged converter parts; not whole-board acceptance.
- Independent last-resort native inspection finds all seven moved footprints
  lost single-A `units/unit/pins` blocks through live IPC serialization. Other
  structure,157models/attributes/TPexclusions/outline/boarditems pass. NO-GO
  for canonical despite passing geometry; no metadata-loss waiver made.
- Tested existing revision-checked closed-board MCP path on a fresh never-live
  copy after normal editor closure. Reachable KiCad background IPC returned
  AS_UNHANDLED for document enumeration; tool REFUSED before mutation. Fresh
  copy remainsA66. No guard bypass, server restart, force-kill or tool repair.
- Native work STOPPED pending narrow authorization for native-editor placement
  outside the MCP-only skill. All35canonical preimages remain unchanged. No
  new firmware/runtime/hardware tests, simulation, procurement or fab release.
- [Task/evidence and proposed next block](../docs/agentic/work/pcb-a-layout-phase1-20261017.md).

## 2026-10-17: Main PCB metadata update applied through native KiCad

- User approved a bounded native-GUI fallback after the MCP refusal below.
  Saved main preview exactly equals the independently accepted copy preview:
  211existing-footprint field transfers,188one-to-one source-path normalizations,
  no footprint add/delete/replacement or pad-net reassignment. No library refresh.
- Applied to main; restored TP1–TP20 Exclude From Position Files and saved.
  Saved board SHA256 a66a48c92734ac0137cbce4112dca64888c50b07bf94f0e7b67bc0a0c4e3ca77.
  Main placement CSV exactly equals the qualified copy's191non-TP references.
  Copper/mask/paste/outline SVG bodies exactly match the original baseline.
- Saved DRC now624:474unrouted errors,146library warnings,4intentional unassigned
  reservations. All199field mismatch warnings are gone; ERC0errors/0warnings.
- Only board and project settings changed among35native inputs. Native10adds
  nine default setting paths, without changing existing values; main settings
  byte-match the qualified copy. All schematic/library/.prl files are unchanged.
- Copy and main save/reopen/211footprint/638pad/ALLgraphics/UUID checks passed.
  Final independent metadata-only gate GO; native editors/manager closed
  normally. Source-to-PCB METADATA synchronization is COMPLETE, not the library
  refresh or full design. No routing/fabrication/hardware release.
- Final reopened evidence: `native-main-reopened-20261017.json`, SHA256
  c2c243aa34acb772c15a5a7b71e926035f125ed2d9cdff7f6610261af4d92f36.
  Focused guard tests11/11PASS. Next: footprint/library qualification and
  deliberate placement/power routing of the converter/support staging blocks.
- [Evidence and remaining qualification holds](../docs/agentic/work/pcb-a-library-partnumber-cleanup-20261014.md).

## 2026-10-17: Earlier MCP copy trial refused safely (superseded above)

- Exact-copy preview accepted211metadata-only existing-footprint updates.
  Actual apply was refused before commit because native C1metadata readback
  differed from the requested transfer; native staging dropped, no save called.
- Independent NO-GO for main application. All35main/copy files match the
  preimage; both saved boards remain8ea702.... Main PCB NOT updated in this step.
  Canonical schematic metadata from2026-10-16 remains complete and unchanged.
- No new tool-repair loop, global installation, library refresh or file rewrite.
  Native KiCad GUI trial requires an explicit exception to the MCP-only skill
  rule and available desktop input. Task-owned COPY editor may remain open.
- [Failure evidence and next bounded option](../docs/agentic/work/pcb-a-library-partnumber-cleanup-20261014.md).

## 2026-10-16: Main schematic metadata cleanup applied and verified

- Canonical nine child sheets now contain the independently qualified hidden
  metadata update for185references. Values, footprints, component identities,
  wiring, safety/UI behavior and all ten rendered drawing bodies are unchanged.
- Fresh main native exports match the qualified copy:215components,146nets,
  593pin memberships;188consistent exact MPN alias pairs; ERC0errors/0warnings.
  New identifiers remain source-selection proposals, not purchasing approval.
- Only nine schematic files changed among the35tracked native inputs. The root,
  all libraries, project settings and PCB remain byte-identical. Main board SHA
  8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52.
- Library refresh is DEFERRED: the latest C1copy trial still regenerated pad
  identifiers. The guard stopped before save; no failed library refresh is in
  the main project. Source-to-PCB metadata synchronization is also pending.
  The prior823board DRC findings are NOT claimed reduced by schematic metadata.
- Retain MOD1 assembly identity and D6/D9drawing holds,20copper pads and four
  intentional reservations; physical/current/thermal/process/firmware holds
  remain. Board is unrouted staging, not fabrication-ready.
- Saved main hierarchy reloaded through native CLI for BOM/netlist/ERC/SVG;
  timestamp-only SVG equality proves no new drawing change, not a new complete
  legibility approval. All35original backup files are retained. Stale locks were
  preserved separately only after proving no editor process owned them.
- Evidence: `_library_partnumber_cleanup_20261014/canonical-metadata-final.json`,
  `canonical-after-metadata.net`, `canonical-after-metadata-bom.csv`,
  `canonical-after-metadata-erc.json`, `schematic-canonical-final/` and
  `after-canonical-metadata-manifest.json`. Final independent review recorded in
  the linked task packet. No installed/global tooling change or robot operation.
- [Task, current scope and qualification](../docs/agentic/work/pcb-a-library-partnumber-cleanup-20261014.md).

## 2026-10-14: Library and part-number cleanup in progress

- User-authorized follow-on uses a35-file byte-verified backup and disposable
  copy; canonical native files remain unchanged at this checkpoint. Full
  actual-copy baseline includes211footprints/638pads/all footprint graphics.
- Fresh audit covers215references:71existing identifiers,117supported new
  physical proposals, two LED drawing holds, retained MOD1 assembly identity
  hold,20copper test pads and4intentional unassigned reservations. Hidden
  metadata plan changes185references without values/footprints/circuit edits.
- C3 candidate is Panasonic EEUFR1H100 unsuffixed straight-lead10uF50V/D5/P2;
  Q12 is current Nexperia OPN PMV20XNER. Physical/thermal/sample qualification
  stays open; no order or fabrication release.
- Representative disposable tests exposed pad-UUID regeneration and a compact
  schematic metadata insertion defect. Failed artifacts preserved, copy
  restored byte-for-byte, canonical never edited. Bounded local connector
  repairs and independent source/copy qualification are pending; installed
  Konnect remains unchanged. No broad native refresh or warning suppression.
- Task-local cleanup helper passed independent source review after11focused
  refusal/preservation tests. This is not native cleanup completion: repaired
  candidate source gate, actual metadata/library apply, save/reopen/graph/ERC/
  DRC and final review remain. Current main DRC baseline remains823findings.
- [Task, provenance and recovery evidence](../docs/agentic/work/pcb-a-library-partnumber-cleanup-20261014.md).

## 2026-10-14: Main PCB-A converter integration saved and reopened

- Canonical PCB-A now211FP, replacing only obsolete MOD2/MOD3 adapters with
  direct TDK i1C/TI TPSM63610 footprints plus21support parts. All188retained
  component placements/libraries and original568pad records preserved, apart
  from7approved regulated-output net aliases. No other circuit/safety/UI change.
- Native integration qualified on disposable copy first, including independent
  source/geometry/config reviews; exact pinned plan then applied on canonical
  with a byte-identical original board/.pro/.prl backup. No global MCP install.
- Main saved/closed normally/reopened. Primary persistence PASS:211inventory,
  638physical pads/618numbered padnets, fourcustom USB power-pad polygons,
  all22mask margins and20converter graphics. Native paste crop is byte-identical
  to independently accepted copy image with12filled zero-stroke windows.
  Final independent canonical recheck PASS for staged integration only.
- New23parts are deliberately parked beyond the current outline, separated
  from old placements, NOT a completed power-loop layout or board-size change.
  This removes generic automatic-placement shorts; functional layout is next.
- Fresh canonical ERC0. Saved DRC823findings:474unrouted errors,
  146library mismatch warnings(123baseline+23new),199field warnings and4approved
  missing footprints(K2/RPRE1/J7/J11). No physical short/clearance error.
  Eleven new missing-MPN warnings(C50-C58/MOD2/R90) are explicit metadata/BOM
  debt, not permission to fabricate or silently refresh all libraries.
- Main PCB SHA8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52.
  .pro/.prl remained c738...7642/9b1e...2c58 after final normal closure; audit PASS.
  All32schematic/library manifest files remain byte-identical to the preceding approved
  direct schematic integration. Firmware/hardware/simulation were not run.
- Next: reconcile footprint-library/MPN/datasheet metadata without changing
  proven geometry or unrelated fields; deliberate Orin/USB placement in PCB-A;
  power-loop/quiet-feedback/Kelvin/return constraints; qualified copper/rules
  and thermal/process/component holds before routing and manufacturing review.
  Use the pinned local candidate for schematic synchronization: installed
  Konnect still has the original root/custom-transfer limitation.
  No user choice is needed to start this next bounded task. Use KiCad10 for
  the saved board; converter transfer is complete, not overall PCB development.
- [Evidence and exact commands](../docs/agentic/work/konnect-custom-pad-transfer-20261014.md).

## 2026-10-14: Native converter transfer applied on disposable copy

- Isolated Konnect root-identity/custom-pad/staged-response repair, no global
  installation change. Fresh pinned candidate SHA9e70b09845727694a96c1b27a2b4bddec79826fcbdb37221e47f17fa88feabab.
  Focused14custom/21identity and locked2307workspace tests pass(45ignored).
  Strict Clippy fails only on pre-existing Windows meta_tools.rs862constant.
- Exact actual JSON-RPC copy plan applied:23new converter footprints,
  6source-field updates,7regulated output net aliases;211FP in live copy.
  Primary checks preserve188existing poses/libraries/568existing pad records
  and validate618numbered padnets against215component/146net schematic.
  MOD3fourcustom lands/all22mask margins and12paste outlines preserved.
- Copy remains deliberately unsaved while independent geometry review runs.
  Save/reopen/DRC/parity/native fill-stroke evidence remain pending.
  Canonical board remains190FP/SHA910f...2aa4; no routing or physical qualification.
- Independent project-config review closes only the staged-migration HOLD:
  old constraints/severities retained; new native-default ignored via/tuning
  checks are not fabrication waivers. Review/enable before routing/tuning,
  deliberately select zone settings before copper pours.
- [Current packet](../docs/agentic/work/konnect-custom-pad-transfer-20261014.md)
  separates applied test-copy work from pending canonical/physical qualification.

## 2026-10-13: Direct converter schematic integrated; PCB sync pending

- Kartik requested Orin/USB converter module and support components directly
  on PCB-A to reduce separate boards/connectors/wiring. Retain packaged TDK i1C
  and TI TPSM63610, not a discrete regulator redesign. MOD1 remains unchanged.
- Electrical lead owns native files with verified backup; coordinator owns
  canonical plans/tracker; focused independent review follows final source.
  Redundant converter headers/harness codes H05–H08 are retired in the plans.
- Preserve F6->conversion->RSH3->Orin and F8->conversion->U9->RSH4->J6/hub.
  USB primary-OV/RevB/startup proposals and their holds remain separate.
- [Task packet](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
  records actual applied schematic and physical-board results separately.
  Root/06 and new08/09 now give215parts/146nets/ERC0;192other component
  identities/legacy pin groups retained. MOD2raw/C50-C55/R90 and MOD3raw/
  C56-C64/R91-R95 imported without standalone headers/mounts. Independent
  electrical and final root/06/08/09 visual PASS after two label spacing repairs.
  Correct evidence:4overviews/10close views; untouched6pages not re-reviewed.
- Verified canonical live IPC/fourlayers/190FP, then supported sync DRY RUN
  returns190identity conflicts/0applied changes. Board/project remain unchanged;
  target211FP is pending. No relinking, root stripping, library refresh or board save.
  Saved board DRC439unconnected/123library/258parity; not fabrication-ready.
- Host viewer closed normally; automatic .pro schema/default changes and .prl
  column-width changes were caught by strict byte checks.47original files remain
  exact; old constraints/severities unchanged, but5new severity entries/zone
  defaults/netsettings schema require compatibility review. Strict preservation
  FAIL/config HOLD is separate from schematic PASS. No hidden exemption/restore.

## 2026-10-13: Autonomous copy continuation

- User requested no further manual KiCad-operation asks. Earlier F8 requests
  below are historical, not the current required user step.
- Backed-up PCB-A COPY native save applied;190full component records and
  zero tracks preserved. Board generator10.0 / schematic9.0; reopen and full
  migration gate remain incomplete. DRC0design-rule/library,194parity,439unrouted.
- Dry-run sync refuses190root-path identity cases matching Konnect issue723;
  no relinking, root stripping or sync mutation. All72active source files unchanged.
- Independent overview/close readability:8main pages PASS; both converter flags
  still have text collisions. Orin return label repaired; flag-field MCP rejected
  both edits. Fresh converter inventories/graphs preserved and ERC0; not visual PASS.
- Model inspection38groups:27with/11without models. Stock archive partial5files;
  exact XT30 source missing, no substitute/rebinding. No active promotion.
- [Current checkpoint](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md)
  supersedes old pending-user instructions. Converter integration onto PCB-A is
  possible but remains an architecture question, not an applied design change.

## 2026-10-13: Disposable native synchronization verified

- Kartik completed native F8/library updates through the existing test project
  manager. Fresh ERC0; DRC0library/geometry/metadata,4intentional unrouted items.
  The cleared checks remain enabled, with unchanged severities and no exclusions.
- Exact4-part/3-net graph,8pin memberships, component identity/placement/rotation
  and the single0.25mm trace are preserved by live IPC readback. R1 nominal pad
  width differs1nm from the original truncated value; pad2position differs1nm.
  Bounded native sync PASS, not an exact-geometry or automatic-MCP-sync pass.
- Fresh trial-root visual PASS; all72canonical folder files still unchanged.
  Next native field sync is on the isolated PCB-A COPY only, without footprint
  replacement/deletion/re-linking or a library refresh. No active promotion.
  [Evidence](_kicad10_migration_20261013/trial-after-native-checks.json).

## 2026-10-13: KiCad 10 migration copies and editor recovery

- Recovered the disposable PCB editor after accidental closure. No AMR board
  was opened for mutation. Trial library refresh removed three of four library
  warnings; one library, four metadata warnings and four unrouted items remain.
  Exact pad serialization was not preserved, including a 1 nm R1 pad change.
  Native KiCad update on the test project is pending user action.
- Prepared PCB-A, Orin and USB folder copies: 72 active files hash-verified
  unchanged. Archived 44 used KiCad 9 electrical library assets and registered
  project-relative paths through Konnect in the copies only. Six copy tables
  changed; native circuits, projects, boards, pad nets and copper are unchanged.
- Copy ERC0 for all three and exact complete graphs: 194parts/135nets,
  10parts/5nets,17parts/12nets. Copy DRC0 design-rule/library findings after
  freezing dependencies; still190/10/17 metadata warnings, four intentional
  PCB-A DNP cases, and439/27/50unconnected. These are NOT clean/routed boards.
- Model paths, native save/reopen, all-sheet appearance and independent
  migration review remain pending. No active promotion or electrical HOLD
  closure. [Checkpoint](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md).

## 2026-10-13: KiCad 10 and Konnect evaluation

- Paused electrical implementation for Kartik's requested MCP comparison.
  [Evaluation and recommendation](KICAD10_MCP_EVALUATION.md): broader configured
  live PCB capability, but staged migration only. No whole-project upgrade.
- Konnect 0.13.0 / KiCad 10.0.6 created a disposable four-part project and
  verified live placement, rotation, a trace and ordered save/DRC readback.
  Automatic schematic connection shorted the intended three nets into one;
  ERC did not detect the intent error. Explicit paths repaired the test only.
  Quick netlist summary omits unlabelled wired nets; use the full export.
  Sync left four footprint-library and four metadata parity warnings. These
  remain an evaluation limitation, not waived findings on a released design.
- Before the comparison, two project-only library bindings retained KiCad 9
  Package_SO/Sensor_Energy. This resolved eight KiCad 10 INA226 library warnings
  without refreshing parts. Old/new pad-row X differs by 0.05 mm: no blind rename.
  Native/table backups retained. Absolute host paths are a compatibility bridge.
- Fresh main ERC through Konnect/KiCad 10: zero findings, 194 parts/135 nets;
  complete exported graph preserved. All eight main schematic files, main
  board/project and USB/Orin boards unchanged. Only the two library tables
  changed; no circuit or copper edit. Main DRC/readability not re-reviewed here.
- Three alternating component queries measured median 3.935 s legacy versus
  2.235 s Konnect. Small RPC sample only; no general speed/token guarantee.
  Current eager toolset loading is not an optimized context setup. No global
  settings, robot state, purchasing or manufacturing action changed.


## 2026-10-13: USB startup detail and C8 active-listed alternate

- Converter C8 now selects KEMET C0805C104K5RACTU, replacing the warned-lifecycle
  Murata candidate. Maker exact-sheet and dated India catalogs checked. Only
  three hidden fields changed after verified backup; native graph/value/footprint/
  UUID and board unchanged. New schSHA497ff5df2f7d84ffb007317a6e938c0609674acf5f916307ce071fc180af798b.
  Fresh ERC0/DRC0geometry/0parity/50unconnected; primary overview/close visual PASS.
  Catalog availability is not an order or assembled-capacitance guarantee.
- Created separate [startup guard detail](_usb_startup_20261013/Startup_Detail/README.md):
  TLV803EA24DCKR supervisor +74AUP1G07GW,125 open-drain buffer,150k/220k EN
  network and two100nF bypass caps. Six physical parts include two resistor
  replacements; eventual combined RevB would have27physical parts, NOT29.
  Two existing endpoints excluded from BOM/board; five nets including one NC.
- Fresh ERC0; exact four signal-net maps, IC maker pins/types, nominal pad
  numbers and selected MPNs checked. Conditional EN HIGH>=1.353729V, but
  unknown intermediate-input/supervisor leakage, low/open/backpowered REF and
  fast-collapse/ref-settling dynamics remain HOLD. Not all-ramp protection.
- Footer/title clipping was corrected after verified backup. Only five drawing
  fields changed; native graph preserved. Final primary full-page/close visual
  PASS; independent review status and exact commands in the work packet.
- Main PCB-A/Sheet06, R45=33.2k, frozen RevB and USB/Orin boards byte-preserved;
  no main integration, guard PCB, routing, simulation, hardware or purchase.
  [Work packet](../docs/agentic/work/pcb-a-usb-startup-20261013.md).

## 2026-10-13: USB protection RevB and converter MPN closure

- Selected C8/C9/R4/R5 exact nominal MPNs in the converter schematic after
  verified native backup. Added only12hidden metadata fields; all graph/value/
  footprint/UUID objects and the entire USB/main PCB remain unchanged. All17
  electrical references now have selected MPNs; lifecycle/stock/rating still HOLD.
  Fresh ERC0/DRC0geometry/0parity/50unconnected; independent metadata/native
  changed-page source and visual PASS. Current schSHAfe82127a576651422ba617b88571c74552594e8d042235eef44fa5a0531c3862.
- Created separate RevB control detail using REF5025EIDR, TLV1812DR and
  SN74LVC1G97DBVR Schmitt AND:23physical parts+2excluded endpoint contexts,
  21nets/ERC0. Exact graph/pin/package check and primary full-sheet/close visual
  review PASS. Independent RevB review pending: reviewer stopped out of credits.
  Not a new PCB or23net main-board additions; see work packet for findings.
- Lead's interval model removes analogue EN wired-OR leakage terms. Conditional
  reset margin16.492mV; EN HIGH>=2.39045V/LOW<=0.09972V.33k EN pull-down
  gives<=0.33997V only at exactlyzero logicVCC under specified leakage screen.
  Common-mode/supply accuracy, exact2.5VSchmitt/logicICC, ramp/partialbrownout,
  backfeed, dynamic fault energy and physical qualification remain HOLD.
- Corrected raw-supply ERC flag and two drawing collisions under verified RevB
  backup, then re-exported. Maker pin drawings/truth table inspected using PDF
  skill. All main sources/controls and R45 remain unchanged; no integration.
- Added routing preparation constraints; no tracks/vias/zones introduced.
  Evidence `_usb_margin_20261013/`,
  [work packet](../docs/agentic/work/pcb-a-usb-margins-20261013.md).
  No simulation, firmware/runtime, purchase, energizing or fabrication release.

## 2026-10-13: USB native candidates and placement checks

- New separately editable `AMR_USB_Converter/` project:17 electrical components,
  12 nets including3intentional isolated NCs; nominal70x95mm four-layer unrouted
  PCB with21footprints/70pads (four board-only mounts). Local symbol/footprint
  tables are portable; raw TPSM63610 land was checked against actual maker drawing.
- Verified new-board backup before correcting4capacitor X positions and R4's
  reference field; a second verified backup preceded J1/J2+2mm moves for edge
  margin. Initial8geometry/text findings became0, with50unconnected
  items and0schematic parity issues. Maker pad geometry and circuit unchanged;
  no custom clearance exception. No tracks, vias or zones have been added.
- Separate primary-OV explanatory candidate has18graph components/15nets,
  11NEW physical parts and7existing context symbols excluded from BOM/board.
  Both one-sheet native schematics have fresh ERC0 and independent bounded
  electrical/readability PASS. Final board-preview review is in the work packet.
- Electrical lead selected BSS138BK,215 G1/S2/D3 with proposed330ohm/10k gate
  network. Q6 maker VGS0 hot leakage is included in the saved corner calculation.
  Comparator HiZ leakage is TYP, not a guaranteed max; hot nonzero-gate/reset/
  brownout/sink behavior, dynamic peaks and full hot loop drop remain HOLD.
- Main PCB-A/Sheet06 and the reviewed Orin board hashes remain unchanged.
  Main R45=33.2k, U9 current limit/path and connector allocations are preserved.
  No candidate OV integration or backup-OVLO increase is claimed. Source checker
  verifies every USB numbered pad/net/path,62electrical+8NPTH pads, exact raw land,
  context exclusion, fresh ERC/DRC and placement-only delta.
- Evidence: `PCB/_usb_design_20261012/`,
  [USB project](AMR_USB_Converter/README.md),
  [work packet](../docs/agentic/work/pcb-a-usb-design-20261012.md).
  No simulation, firmware/runtime, purchase, energizing or manufacturing release.

## 2026-10-12: Converter-boundary closure and support circuits

- Confirmed main board still matched the reviewed2026-10-10 saved SHA; editors
  closed/no locks. Verified14native/table files and11local footprints in
  `AMR_Power_Safety_A/backup-before-converter-boundary-20261012/` before changes.
- MOD2 changed from generic01x06 to already-cached01x04, with origin shifted
 2.54mm so all four real power-pin endpoints remain EXACTLY in place. Removed
 ONLY its two unused pin UUIDs, two NC markers and two unused board-net declarations.
 Hidden description/two existing Sheet06 notes now distinguish the supported
 four-wire PCB-A interface from raw i1C enable/trim owned by its daughtercard.
- Current main source194components/135nets/190footprints/600pads, ERC0 and
 DRC0violations/439unconnected/4intentional-DNP parity warnings. All real net
 memberships, board pads/placement and other native files/root are preserved.
 The net count fell only because the two isolated obsolete placeholders vanished.
- Power budget corrected to F8 intended populated, nominal6A U9 protected hub
 path and8A converter reserve; no new8A AUX output or changed current setting.
- Bounded Sheet06 overview/close views reviewed by primary; independent review
 and converter support recommendations are recorded in the continuation packet.
 Raw converter lands, hot-current/thermal/endpoint and fabrication qualification
 remain separate gates; no routing, firmware, purchase or energizing.
- Evidence: `_converter_closure_20261012/` and
 [work packet](../docs/agentic/work/pcb-a-converter-closure-20261012.md).
 Earlier source counts/NC5/6 descriptions below are historical.

### Orin daughtercard and USB review completed at source-draft level

- Actual suppliedi1C rev6 PDF drawing inspected; recommended TOP-view six-pin
  map implemented, not inferred from unreadable downloads. Engineering1.6mm
  drill/3mm pad proposals remain fit/process/current HOLD.
- New editable `AMR_Orin_Converter/` project copied byte-identically from the
  reviewed isolated candidate, with portable local tables/libraries. Ten electrical
  components, five nets,14footprints/40pads including four board-only NPTH mounts;
  proposed70x95mm two-layer placement, zero routing.
- Corrected auto-enable-net slash encoding, two mounting-hole reference positions,
  explicit mechanical-only flags and one drawing-note overlap. Exact allowed
  before/after objects and all32numbered electrical padnets checked. No circuit change.
- Fresh candidate and promoted ERC0; DRC0placement/0parity/27unconnected.
  Final independent schematic and board-preview bounded visual PASS.
  SourceSHAf8fbb5d6b3cfd289ced3c0082a02e3b548ed43cf7d193bdd8d712fc2751f1c65;
  boardSHA25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9.
- USB recommendation remains a report/proposal only: TPSM63610 + independent
  REF5025/TLV1821 OV monitor. Fixed stale helper2.00M to proposed2.21M; saved
  calculation JSON agrees exactly. Q6 hot off-state leakage is explicitly excluded
  and blocks integration/R45 changes until bounded. Native protection unchanged.
- Orin5A is a conservative planning screen, not a hardware output limit;60W does
  not close63W allocation. Carrier voltage/polarity, capacitance, current/thermal,
  coding and manufacturing qualification still HOLD. No immediate user input
  needed for the next source-design work; no fabrication/firmware/runtime/hardware.

## 2026-10-10: Physical interfaces and initial PCB staging

- Verified backup: `AMR_Power_Safety_A/backup-before-physical-closure-20261010/`;
  editors closed/no locks. Primary applied native changes; bounded electrical
  and hardware specialists supplied packets, followed by read-only safety review.
- Assigned J2 six-leg Phoenix, J8/J10 maker-derived C-Grid, held legacy J4 XT30,
  K1 round-hole draft, and MOD1/2/3 two-header power-interface footprints.
  Converter interfaces are NOT raw modules or completed daughtercards.
- Corrected F8 to populated in the intended assembly; it is the sole USB feed.
  Added F1's explicit positive-only external-fuse-loop header interface and
  supported04980900ZXT holder/0498030.M fuse candidate as separate assembly items.
  Updated Sheets01/02/06 notes, converter tolerances and mounting/assembly boundaries.
  Electrical endpoints, wires, labels and root hierarchy remain unchanged.
- Fresh source checks:194 components,137 nets,190 assigned footprints, ERC0.
  Only blanks are J7/J11/K2/RPRE1 intentional DNP reservations.
- Created the actual native PCB:190 footprints,600 physical pads, four provisional
  copper layers and a240x180mm outline. ZERO tracks/vias/zones. This is spacious
  functional-family staging, NOT routing-optimized placement or an enclosure freeze.
- KiCad parser, every pad/net and schematic path, bounds and TP BOM intent PASS.
  Native net-name encoding corrected without changing endpoints/positions/UUIDs.
  DRC:0 geometry/text violations,439 unconnected items,6 explained parity warnings:
  four DNP omitted references above plus MOD2 NC pins5/6 intentionally without copper.
- U10-only pad-to-pad clearance rule0.15mm addresses its nominal VSSOP pad gap;
  other objects retain default0.2mm. Fabricator/process qualification remains open.
- Fresh native PCB overview and close views reviewed by primary and independent
  reviewer; bounded staging visual PASS. This is not a completed routing review.
- F1 pins1/2 are RAW+ outward/FUSED+ return, BOTH positive, neither ground.
  Pad mapping, path and complete preservation of the pre-F1 board independently
  checked. Enlarged the three warning strings to0.8mm after DRC identified0.7mm.
  Hot ampacity, plug coding, supported holder/lug/harness and guarded raw-path
  qualification remain HOLD. No soldered MIDI holder is claimed.
- USB selection has an unresolved output-tolerance/OVLO coordination conflict;
  do not raise the threshold or treat the i6A selection as qualified5V power.
- Evidence: `_physical_closure_20261010/`. See [layout progress](PCB_A_LAYOUT_PROGRESS.md)
  and [work packet](../docs/agentic/work/pcb-a-physical-placement-20261010.md).
  Earlier checkpoints below are historical. No purchase, hardware or release.

## 2026-10-10: Component closure and emergency-status buffer

- Final continuation: RSH1 CSS4J-4026R-1L00F1mOhm maker-derived draft,
  RSH2 WSK25125L000FEA5mOhm, D10 SB560-E3/5460V selected; F1 element
  0498030.M recorded with mounting unresolved.194 components/137nets/ERC0,
  181 footprints assigned. Main/arm calibration must change before use.
- Verified native backup: `AMR_Power_Safety_A/backup-before-component-closure-20261010/`;
  editor closed/no locks. Primary writer integrated bounded electrical and
  hardware specialist packets, followed by independent safety review.
- Implemented selected drivers/suppression, high-power gate feeds, four-terminal
  Orin/USB shunts, USB OVLO, U11A30 and new U13/C36 buffer. Only R60.1/R71.1
  move from `AUX_HEALTHY_NODE` to `AUX_BUF_OUT`; hierarchy remains unchanged.
- IDEC XW1E-BV412MR supersedes ABB. R63/remote EOL are470ohm, pull-up100k.
  Open NO sees only half the rail; minimum-load reliability remains HOLD.
- Assigned ordinary packages, selected ICs/connectors, PCB branch-fuse holders,
  CP relay draft and maker-derived L4 footprints. Input bulk35V; AP2112 caps4.7uF.
- Evidence/inventory/renders: `_design_completion_20261010/`. Whole-root ERC0,
  independent buffer/loop/shunt review and changed Sheet07 visual gate passed.
  Existing STM Enable=true remains a HIGH commissioning hold; firmware deferred.
- [Current closure](PCB_A_COMPONENT_CLOSURE.md) governs remaining work. No
  routing, simulation, purchase or hardware validation. Older checkpoints below
  are historical and superseded where this batch changes parts/values.

## 2026-10-10: Provisional ABB emergency mushroom annotation

- User confirmed editors closed; no editor process or lock remained. Verified
  backup: `AMR_Power_Safety_A/backup-before-abb-estop-20261010/`.
- Changed ONLY text in root and Sheets03/04/07: ABB MPET4-10R, MCBH-00,
  two independent MCB-01 NC blocks and one MCB-10 NO, off-board/panel-supported.
  No PCB-A BOM addition, new PCB-C schematic, symbol, footprint or circuit change.
- Exact component identity/net membership and all non-text native objects PASS:
  192 components /135 named nets unchanged; ERC0 before and after. Native text
  placement/font/UUID preserved. Root hierarchy and all electrical objects unchanged.
- Fresh PDF full-page and close-view inspection of pages1/4/5/8: changed note
  regions readable, no new collisions/clipping. Other pages not visually
  re-reviewed in this bounded pass. Independent review recorded in work note.
- All standard-contact minimum-load uses, including pack-level NC loops, remain
  HOLD. Auxiliary NO3.3V/0.33mA compatibility and inductive switching/suppression
  remain HOLD. No status redesign, purchase or hardware qualification.
- See [selection register](PCB_A_ESTOP_SELECTION.md), `_abb_estop_20261010/`
  and `../docs/agentic/work/pcb-a-abb-estop-20261010.md`. Context-memory validator
  still reports pre-existing stale snapshots; relevant current sources inspected,
  no unrelated snapshot/skill changes made.

## 2026-10-10: Pin-complete relay integration and switching/suppression checks

- K1/K3/K5 each use ONE four-pin, two-unit relay: A contact / B coil. Separate
  L1-L3 representations retired; three relay BOM entries. K1 conditional CB,
  K3/K5 separate approved CP relays. Footprints blank / UNQUALIFIED HOLD.
- Native changes limited to Sheets01/03/04 and AMR_Power.kicad_sym; all wires,
  labels, hierarchy and other component identities preserved. Root unchanged.
  Backup-before-relay-symbols-20261010 verified against14 source hashes;
  no local editor processes or lock files observed before edits.
- Explicit remap check PASS:195->192 components,135->135 named nets, ERC0->0;
  every normalized electrical membership and pin endpoint preserved. Ten other
  native files byte-identical. Fresh changed-page full/close views inspected.
- Source-only duty/polarity/static stress review complete; actual load duty,
  energy, hot pickup and suppressed release qualification remain HOLD.
  Panasonic's >=24V zener guidance exposes a gap in the earlier SMAJ18CA
  candidate. D4/D7 remain TBD; no higher clamp is silently selected.
- See [switching/suppression review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md),
  `_relay_integration_20261010/` and
  `../docs/agentic/work/pcb-a-relay-integration-20261010.md` for current evidence.
  Earlier195-component checkpoints below are historical, not current exports.
- Independent final review: no material actionable defect; scoped logical
  integration, pin maps/BOM, cached library and changed-item readability PASS.
  Source harness16 scenarios, static contracts and helper syntax PASS. Physical
  qualification still HOLD; simulation/hardware NOT RUN. Context validator has
  existing stale-source failures and was not blindly rebaselined.

## 2026-10-10: User-approved common drive/arm relay selection

- K3/K5 each select CP1a-12V / ACP331; TWO separate four-leg relays, not one
  shared relay or power connector. J2 drive/J3 arm remain mechanically different.
- Updated selection, physical pin-map, connector, budget, issue register and
  project tracker. Historical corrected five-leg CPH assets and dated earlier
  calculations are retained and explicitly superseded, not overwritten.
- K5 coil increment0.190W at12V or0.2851W at14.7V nominal20C resistance.
  Three CB+CP+CP coils screen4.0188W at14.7V; -10%R screen4.4653W. F9 contains
  only the two CP coils. LEDs/status/monitor demand and thermal/suppression/
  low-load duty remain open; old5W allowance and fuse values not qualified.
- Working KiCad symbols/footprints unchanged; applicable native integration
  requires pin-complete relays, closed editors, backup and electrical/visual
  checks. See [common relay update](PCB_A_COMMON_RELAY_UPDATE.md) and
  `../docs/agentic/work/pcb-a-common-relay-choice-20261010.md` for fresh checks.
- Fresh root audit PASS195 components/135 named nets/ERC0; all14 native files
  and complete component/net graph unchanged versus physical-map checkpoint.
  KiCad9.0.6 four-leg CP pad/drill check PASS. Source harness16 scenarios and
  static contracts PASS; context snapshots still stale, not blindly refreshed.
  No fresh all-sheet visual pass inferred: no native sheet edit was made.
- Focused independent review scoped PASS after an obsolete budget cross-reference
  and below-clamp gate pull-down current calculation were corrected. No remaining
  material findings in this documentation/map/arithmetic scope; hardware gates open.

## 2026-10-09: Relay physical-map closure and isolated footprint candidates

- [Physical pin-map register](PCB_A_PHYSICAL_PIN_MAPS.md) closes nominal K1 CB,
  K3 CP and K5 CPH Form-A terminal maps against manufacturer drawings. Exact
  public ACP331/ACPP341 DXFs retained/hashed/rendered; no auth/registration.
- CP has4 physical legs; CPH has5, including two common NO legs and no NC
  dummy. Project-owned pad IDs and bottom-to-top mirror are explicit. Candidate
  K5's duplicate output pads both number4 and map to ARM_RELAY_OUT_POS.
- Two review-only CP/CPH footprints and an isolated UNCONNECTED preview board
  are under `_physical_maps_20261009/`; KiCad9.0.6 parser/pad/drill checks PASS.
  Independent review caught K5 vertical slots reusing CP2.0mm; corrected to
  CPH2.5mm after maker-drawing check and regenerated/rechecked candidates.
  Copper, slots/tolerances, current/thermal duty and sample fit remain unqualified;
  no candidate assigned to the working PCB. K1 rectangular-hole process held.
- Connector research identified correct J9 peg A2 instead of flange A1 and
  sequential-row library numbering. Exact maker/cable-side cavity verification
  remains held after public drawing downloads timed out; no guessed pinout.
- Fresh `audit_sources.py` PASS:195 components/135 nets/ERC0, exact native
  hashes and electrical graph unchanged versus India checkpoint. No simulation,
  purchase or hardware. Context-memory validator still fails stale snapshots;
  no memory snapshots silently refreshed. A01/A03/A04/A08 remain OPEN.
- Sole-writer output and bounded read-only relay work recorded in
  `../docs/agentic/work/pcb-a-physical-maps-20261009.md`; independent review
  final bounded PASS after K5 slot correction is recorded there. No K5
  standard-CP substitution adopted. Ratings/fabrication gates remain HOLD.

## 2026-10-09: Exact-part maps, India sourcing and future battery monitoring

- [India parts selection register](PCB_A_INDIA_PARTS_SELECTION.md) now includes
  manufacturer sources, India-facing listings, complete connector assemblies,
  converter pin functions and remaining qualification/orderability gates.
  K1 CB Form-A30/87/85/86 map confirmed. CP/CPH exact Form-A geometry remains
  held; scarce K5 CPH may be replaced by standard CP only after explicit
  coil/load/suppression review. No relay substitution was made.
- Candidate logic headers preserve J8=20/J10=40; separate J9 Mini-Fit battery
  loops remain incompatible with them. J2 Phoenix candidate has3 solder pins
  per potential,6 total. Header/housing/contact/tooling/current and physical
  numbering checks remain open; no generic footprint was assigned.
- MOD2 TDK i1C and MOD3 TDK i6A are conditional PCB-mounted choices. Retain
  MOD1 XL4016/U3 LM2596. Actual carrier/hub, loaded minimum, hot derating,
  trim/enable/sense/decoupling and maker external fuse requirements stay open.
  USB8 A converter capacity does not approve current U9 nominal6 A output path.
- Reserve believed five-wire battery interface for identification and future
  protected communications OR multicell sensing. Raw taps are not a digital
  BMS port and must not go directly to STM/INA226 or existing logic harnesses.
  No auxiliary pinout, connector reference, AFE, pack opening or live test added.
- Root/child netlist/ERC freshly PASS195 components/135 named nets/0 violations.
  All14 native bytes equal prior battery checkpoint; exact component and
  pin/net attributes preserved. Independent scoped review corrected draft
  coil-low and converter net names, then PASS; preserves RSH3/U9 paths.
- Source-only harness16 scenarios/static contracts/focused whitespace PASS;
  stale context-memory validator FAIL remains disclosed, snapshots not changed.
  Exact commands/results in `../docs/agentic/work/pcb-a-india-parts-20261009.md`;
  evidence `_india_parts_20261009/`. No native edit, fresh all-sheet visual
  review, simulation, hardware, purchase or fabrication release in this pass.

## 2026-10-09: Battery evidence, warm power-path screens and R1 correction

- Recorded installed photo: Pro-Range,18 Ah,4Cell12.8 V3C,-20 C to60 C.
  Supplier family supports probable IFR32650 4S3P LiFePO4; exact installed
  revision/BMS limits remain unverified.54 A arithmetic is not a BMS rating.
  Charger14.6 V+/-0.10 V supports a provisional14.7 V normal CV-upper screen,
  not instantaneous maximum; connector/power fields conflict in its PDF.
- User confirmed saved/closed editors. No eeschema/pcbnew process or lock was
  found; fresh byte-verified backup is `_battery_review_20261009/native-before`.
  Independent bounded review accepted changing R1 from100 ohm to4.7k,1%,
  >=0.125 W. Exact resistor package/part remains to select. Sheet01 note updated;
  no other native file changed. R2/D3, all wires and board architecture retained.
- At14.7 V/R1 minimum4653 ohm: any passive DC clamp dissipates<=11.61 mW;
  resistor with gate short<=46.44 mW. This corrects normal-static heat without
  assuming ideal12 V zener operation. Transients, hot leakage, switching,
  physical parts and panel minimum load remain qualification gates.
- Proposed40 C exterior/60 C local electronics air now recorded in power and
  placement constraints; not a battery charge/operation allowance. MainF1=30 A
  remains provisional. Typical MIDI24 A at65 C is only a warm load screen.
  Non-drive budget152.2/188.7 W, converter-loss17.3/21.2 W, plus actual drive
  demand/enclosed heat. RSH1 telemetry wording corrected: excludes upstreamF2.
- Commands PASS: `C:/Users/Kartik/miniconda3/python.exe
  PCB/_battery_review_20261009/audit_battery_review.py --after` and
  `kicad-cli sch export pdf --output PCB/_battery_review_20261009/final.pdf
  PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch`.
  Fresh195 components/135 named nets/ERC0; exact same pin/net memberships;
  only electrical component difference isR1 value. All other native hashes
  equal baseline. Source unchanged during final audit.
- Bounded visual PASS by primary: final PDF page2/Sheet01 overview and close
  views of gate network and updated note; no changed-area overlap/clipping.
  Render helper initially failed text-title lookup, repaired to select verified
  native PDF bookmark, then PASS. Other pages not freshly visually reviewed;
  this is not an all-sheet visual sign-off.
- Full rationale/source links: [battery power-path review](PCB_A_BATTERY_POWER_PATH_REVIEW.md).
  Calculations/backup/exports/images under `_battery_review_20261009`.
  No part freeze, simulation, hardware test, purchasing, firmware or release.
- Final source checks PASS: helper syntax, new-file whitespace, focused
  `git diff --check`, `agent_harness/software/validate_harness.py` (16 scenarios)
  and `run_static_contract_checks.py`. Independent bounded final report,
  source-hash/R1 connectivity and changed-area visual review PASS, no material
  corrections. Context snapshot validator remains pre-existingFAIL; not refreshed.

## 2026-10-09: First relay and coil-driver selection pass

- Completed bounded electrical research plus independent safety review for
  K1/K3/K5. Conditional working candidates: CB1a-T-P-12V / CP1a-12V /
  CP1aH-12V, respectively. No purchase, physical-part freeze or native change.
- Mixed coils screen at 3.683 W at 14.6 V nominal 20 C resistance; existing
  ideal-clamp gate inputs give 4.079 W before other loads. F2 approximately
  2.449 W and F9 1.630 W before LEDs/other circuitry. Old 5 W allowance remains
  unqualified. Main R1/D3 screen gives D3 approximately 0.311 W; thermal
  solution is pending. Battery/BMS, temperature and load limits remain open.
- Current JW catalog rules out the investigated JW relay as a direct-battery
  drop-in. No new regulated coil rail was introduced. Conditional Q1/Q2/Q4,
  D1/D4/D7/D5/D8 choices and explicit D3 HOLD are in the selection report.
- Primary and specialist inspected CB/CPH manufacturer terminal drawings.
  CPH has two internally common NO legs; exact Form A NC-leg presence and
  physical pad map remain unverified. No naive four-pad footprint assigned.
- Fresh command: `C:/Users/Kartik/miniconda3/python.exe
  PCB/_relay_selection_20261009/audit_relay_selection.py` PASS: 195 components,
  135 named nets, zero ERC, exact component attributes/net members versus
  dated final XML, and native hashes unchanged during the audit. Evidence:
  `_relay_selection_20261009/current.xml`, `current-erc.json`, `audit.json`.
  Existing autosave was not promoted or edited. Current electrical identity
  does not imply identity to the older visual rendering.
- Native KiCad files/values/notes unchanged; no fresh all-sheet visual sign-off.
  No simulation, purchases, energization, hardware tests, firmware or release.
  Context-memory validation still FAILS on pre-existing stale snapshots;
  current source was read and stored hashes left untouched.
- Report: [relay-driver selection](PCB_A_RELAY_DRIVER_SELECTION.md). A01/A03
  remain open; A08 now explicitly includes DC inductive mushroom contact duty.
  Source-only helper syntax, focused whitespace, harness validation (16 scenarios)
  and static contract checks PASS. Independent bounded report review found no
  material corrections; its minor K1 coil-path wording refinement was applied.
  Commands/results are in the task packet; hardware readiness remains unverified.

## 2026-10-09: Layout-readiness continuation and root closure

- Resumed the interrupted accepted next-phase plan. Preserved a fresh 14-file
  hash-verified backup at `PCB/_layout_ready_20261008/before-apply-20261009/`;
  native editors absent and no lock before edits. Existing unrelated work retained.
- Prepared and exported the complete root candidate before applying one atomic
  patch. Root is now A2, with spaced hierarchical blocks and 90 short regular-
  labelled port stubs instead of long crossing cables. Qualified label names
  preserve exact existing net names; prefixes do not assign physical-board
  ownership. Child functional wiring and original safety notes remain intact.
- Independent candidate-v3 root visual PASS: full page and four readable crops;
  all 11 preceding candidate caption collisions resolved. Applied root matches
  the reviewed candidate. Fresh applied-root checks PASS: 195 components,
  135 exact named nets/pin memberships, hierarchy identities and ERC 0/0;
  all 13 other native files were byte-identical at that stage.
- Corrected only D10's wrong `1N5824 5A 40V` caption to manufacturer-rated
  `1N5824 5A 30V`. No part substitution or electrical qualification implied.
  Final comparison explicitly permits exactly that single Sheet 06 caption
  change, and proves all remaining component attributes/nets/hierarchy and
  other baseline native files unchanged. Final ERC is zero.
- Final visual checks: unchanged reviewed root source verified; primary
  inspected fresh final Sheet 06 overview and readable D10/regulator crop.
  Other child pages retain the prior MCP-pass evidence, not a new independent
  all-page sign-off. No known source redraw findings remain from these passes;
  physical/electrical qualification remains separate and open.
- Generated final-source component/pin inventory; 195 exported symbols,
  192 board-included, 176 board-included symbols lack footprints. DNP/test-point
  reservations are included, so these are not procurement quantities. Created
  `PCB_A_LAYOUT_ISSUE_REGISTER.md` and `PCB_A_PLACEMENT_CONSTRAINTS.md`.
- Electrical and safety specialists reviewed actual relay realization, fuse
  identity, module/power/thermal budgets, protection and PCB-B/C interfaces.
  Exact U9 YWP0012A footprint drafted separately and KiCad-load checked, but
  remains UNASSIGNED/PROVISIONAL pending independent dimension/process review
  and PCB Power assembly acceptance. No library registration or package change.
- Reconciled U9 nonpolarized passive pin-number text and obsolete architecture
  ERC checkpoint. Current final evidence is under `PCB/_layout_ready_20261008/`:
  `final.xml`, `final-erc.json`, `final.pdf`, `final-verification.json`, inventory,
  candidate crops and `u9-footprint-review.md`.
- Source context validation still FAILS because stored snapshots are stale;
  current task contracts/sources were read, not blindly hash-refreshed. No
  board placement/routing, purchases, firmware implementation, hardware
  operation, personal-memory/policy edit or fabrication release performed.
- Source-only harness validation (16 scenarios), static contract checks,
  helper Python syntax and tracked-change whitespace checks PASS. Primary
  independently inspected U9 maker drawings and asserted saved footprint pad
  geometry through KiCad; source candidate PASS, release gates still open.

Next: close relay terminal/coil realization and actual retained module/carrier/
hub identities, then protection/shunt values and cross-board physical pinouts.
These gates precede footprint/outline freeze; do not restart the existing design.

## 2026-10-08: Additional local label islands replaced with visible wiring

- At Kartik's request, redrew only Sheets 06/07 through guarded, actual KiCad
  MCP calls. A fresh hash-verified 14-file backup is retained at
  `PCB/_mcp_repairs_20261008/local-wires-baseline/`.
- Sheet 07: connected R71/Q13/R74 as a local driver; wired the R65-R67
  reference ladder and R64/C33 filter to U10; joined U10/U11/R68/R60 on their
  existing healthy node; drew R69/U12/Q12 and receiver R70 as a continuous
  optical path. C34/C35 are adjacent, visibly connected supply bypasses.
  Kept PCB-A LOGIC_3V3 separate from PCB-B-local optical receiver bias.
- Sheet 06: placed MOD3 beside U9 and directly wired USB_5V to its input;
  U9-to-RSH4 was already wired and is unchanged. Moved TP14 and its existing
  power flag with the converter output. Wired Q6 drain to EN/UVLO and made
  C30's return explicit, clearing misleading ground text near the divider.
- Fresh full-root netlist/source verification PASS: exactly 195 components,
  135 named nets and their pin memberships preserved; ERC 0 before / 0 after.
  References, values, BOM flags, libraries, hierarchy identities, circuit notes
  and connector pinouts retained. Root, other five children and non-schematic
  project files are byte-identical to the backup. Only USB_AUX_FUSED_POS port
  position changed, not its name, direction or identity.
- Primary inspected both final native page overviews and five readable circuit
  close views. Independent review identified MOD3/C32 caption collisions; these
  were corrected, followed by the Q6 caption clearance check and fresh exports.
  Independent final bounded visual review PASS for both changed sheets;
  reviewer independently confirmed exact net/component equality and hashes.
  Root's existing visual findings remain outside this bounded redraw.
- Latest evidence: `local-wires-final.pdf`, `local-wires-verification.json`,
  `local-wires-source-sha256.json`, native page/crop PNGs and MCP call logs under
  `PCB/_mcp_repairs_20261008/`. Context snapshot validation reports stale entries;
  current source was inspected, without blindly changing snapshots. No ratings,
  simulation, firmware, hardware, PCB traces or manufacturing release work.

## 2026-10-08: Sheet 07 pull-down branches visibly connected

- At Kartik's request, used actual MCP operations to redraw R51/Q7, R53/Q8,
  R55/Q9, R57/Q10, R59/Q11 and R73/Q12 as local base/gate pull-down branches
  with common emitter/source returns. Resistors rotated vertically; captions
  and labels spaced clearly; six T-junction dots verified.
- Fresh editor-closed/lock checks and verified 14-file backup at
  `PCB/_mcp_repairs_20261008/pulldowns-baseline/`. Only Sheet 07 changed;
  root, other children and non-schematic project files remain byte-identical.
- Exact values/identities/connectivity preserved: 195 components, 135 named
  nets, before/after ERC 0/0. Final Sheet 07 overview and four close views
  inspected: bounded visual PASS, not resolution of root layout findings.
- Repaired a local MCP child-sheet junction insertion bug with a backed-up
  source patch and five passing isolated regression tests. No direct native
  schematic edits; no firmware, hardware, ratings or trace-layout changes.
- Current evidence and full command log:
  `PCB/_mcp_repairs_20261008/README.md`, `pulldowns-final.pdf` and
  `pulldowns-verification.json`. Earlier export/checker checkpoints are historical.

## 2026-10-08: Working-project sheet-by-sheet MCP repairs, resumed and verified

- Supersedes the isolated-pilot checkpoint below: actual working Sheets 01, 03,
  05, 06 and 07 are now repaired through real KiCad MCP calls. Sheets 02/04 were
  reviewed and left unchanged. A verified 14-file baseline is preserved at
  `PCB/_mcp_repairs_20261008/baseline/`; editor/lock checks guarded native writes.
- Cleared identified resistor/capacitor/monitor and label/body collisions,
  including R1, U5/U6, R42/C32/Q6, MOD1–MOD3 and C14. Rerouted C4's return clear
  of the drive indicator explanation. Replaced six Sheet 07 same-net local
  label islands with visible wires and joined R63/R64 without changing nets.
- Final and resumed native checks PASS: 195 component identities/full values,
  135 exact named nets/pin memberships and zero ERC violations. Hierarchy,
  symbol pin geometry, explanation text and non-schematic files preserved.
  MCP automatically removed two redundant collinear Sheet 03 junction dots;
  the checker explicitly proves no pin/branch connection was removed.
- All eight final page overviews plus readable affected-region views inspected.
  Child findings in this pass are cleared. Full-project visual gate remains
  FINDINGS: root inter-sheet wiring crosses sheet interiors. The MCP lacks an
  existing hierarchical-box reposition/resize tool; root remains unchanged,
  pending an accepted direct/native redraw or a tested MCP extension.
- Read-only specialist reviewed successive crops. Usage limits interrupted its
  final all-page sign-off; primary completed final-page and C14 visual checks.
  Do not claim completed independent all-page approval or fabrication readiness.
- Actual calls, before/after PDF/XML/ERC/PNGs, preservation checker and detailed
  handoff: `PCB/_mcp_repairs_20261008/README.md`. Native chat-tool discovery still
  needs reload; this pass used a local stdio MCP client. No automatic declutter,
  firmware, hardware operation, ratings qualification or trace layout.

## 2026-10-08: KiCad MCP installed; isolated Sheet 06 pilot, originals untouched

- Installed `mixelpixx/KiCAD-MCP-Server` stable 2.8.2, commit
  `670d2a9c48e1588f2e07edaf656b5e301fc55a50`, in the dedicated Codex tools directory.
  Registered `kicad` with 18 verified schematic tools and a backed-up configuration.
  Tested actual stdio MCP handshake/tool calls; this chat's native tool catalog
  has not reloaded, so restart/connection verification remains necessary.
- Superseding visual evidence: the prior blanket justification pass regressed
  rotated labels at R42/C32/Q6 on Sheet 06. The earlier statement that identified
  text collisions were all repaired was too strong; the whole-project visual
  gate remains FINDINGS, including these defects in the working source.
- Created hash-verified 14-file baseline and separate project copy under
  `PCB/_mcp_pilot_20261008/`. MCP automatic declutter missed the known failures;
  pin-aware automatic orientation also failed visual review and was discarded.
  The failed cosmetic tool is excluded from the configured Codex allowlist.
- Explicit MCP label edits on the copy resolve three label/body collisions,
  preserving names/anchors; three label UUIDs and their display fonts change.
  Final native Sheet 06 page and target-region images inspected. Exact source
  and full-root graph checks PASS: 195 components, 135 nets, before/after ERC 0/0.
  All 14 working files remain hash-identical to the new baseline.
- This is a successful bounded tooling pilot, not completion of all-sheet
  readability. No working schematic repairs, wiring changes or hardware actions.
  Details, exact commands, limitations and final preview:
  `PCB/_mcp_pilot_20261008/README.md` and `targeted-usb-control.png`.

## 2026-10-08: Whole-project text/field cleanup; visual gate remains open

- User authorized repairs to the all-sheet readability findings. Confirmed the
  schematic/PCB editors absent and no active schematic lock. Created a verified
  14-file backup at
  `PCB/AMR_Power_Safety_A/backup-before-full-readability-20261008`.
- Updated root and all seven children: reflowed existing explanations into clear
  margins/bottom areas, increased note readability, corrected label justification
  and moved crowded references/values. Root and Sheets 01/03/04/05/06 use A3;
  Sheet 02 remains A4; Sheet 07 uses A2. Page size changes alone do not resolve
  root routing density.
- Specific fixes include the root Connectors heading and Pack Entry filename,
  Sheet 05 C24/C25 fields, U2 concise display text (actual value preserved), TP2
  graphic/fields, Sheet 06 D10 value, and Sheet 07 resistor/transistor/conditioning
  fields and adjacent labels. Existing safety explanations are preserved word for
  word apart from whitespace; the U2 display caption is the sole added note.
- Two proposed broader geometry/wiring patches were rejected by the automatic
  safeguard and were not applied. No workaround or partial rerouting was used.
  All original wire, junction and no-connect geometry remains identical. Root
  sheet ports, component electrical pin anchors, identities, values, footprints,
  embedded libraries and all net memberships remain unchanged.
- Electrical/source gate: PASS. Fresh KiCad netlist comparison confirms exactly
  195 components and 135 net memberships; final ERC reports zero violations.
  `python PCB/_readability_cleanup_20261008/verify_cleanup.py` passes preservation
  checks across all eight native sheets. An intermediate invalid centred-field
  justification was repaired before final export; final native files load fully.
- Visual gate: FINDINGS, not overall PASS. Fresh final root plus all seven child
  pages inspected, with readable close views of crowded monitoring, buck and
  connector driver/conditioning blocks. Text collisions identified in this pass
  were repaired and re-rendered. Remaining: dense root inter-sheet wires, including
  runs through sheet interiors; and six local series connections on Sheet 07
  still represented by paired labels instead of short direct wires.
- Pending user approval: reorganize root sheet/wire geometry while preserving
  hierarchy and electrical nets, and visibly join R50/Q7, R52/Q8, R54/Q9, R56/Q10,
  R58/Q11 and R60/Q12 on their already-shared nets. Re-run preservation/ERC and
  the visual gate after those changes. Do not treat this text-only pass as meeting
  the complete readability review.
- Latest source-derived PDF, XML, ERC, page images and checker are under
  `PCB/_readability_cleanup_20261008/`. Earlier crops can show intermediate states;
  `after.pdf` and `final-page-*.png` match the final saved source.
- `python agent_harness/software/validate_context_memory.py`: FAIL, 23 stale source
  snapshots across prior/current changes. Current native source was read directly;
  snapshots were not blindly rebaselined. Independent specialist review was not
  available in this pass; implementation and verification were performed directly.
- No part/rating qualification, board trace layout, firmware, simulation,
  hardware operation or fabrication release was performed.

## 2026-10-08: Local LED-resistor readability redraw

- User requested component-change accounting and visibly connected LED resistors.
  Compared every native sheet against the P4 pre-completion backup: only Sheet 07
  added physical components (36 total: Q7-Q13, U10-U12, C33-C35, R50-R60 and
  R63-R74); none removed in that pass. K4/K6 removals belong to the earlier
  automatic-power/UI architecture migration, not the completion pass.
- Confirmed schematic editor absent and no lock (project manager alone open).
  Fresh hash-verified 14-file backup:
  `PCB/AMR_Power_Safety_A/backup-before-led-readability-20261008`.
- Sheets 03/04: moved existing R10/D6 and R16/D9 into compact standalone local
  indicator blocks. Each resistor connects directly to its LED with a short wire;
  supply/return labels connect the block to the same existing rails. Horizontal
  values and power-presence notes improve readability. No component, value,
  polarity or functional connection changed. Other native files unchanged.
- PCB-C bare panel LEDs and their provisional 470-ohm series resistors remain
  PCB-C requirements; do not add them as populated PCB-A parts. Sheet 07 remains
  the panel sink-driver interface, not the panel LED assembly.
- Fresh root XML/ERC/PDF exported with KiCad 9.0.6. Before/after ERC: zero.
  `python PCB/_review_led_readability/verify_readability.py`: PASS, exact component
  values/footprints and all net memberships identical (195 components, 135 nets).
  Only 03/04 hashes changed. Both affected final rendered pages visually reviewed.
  Latest PDF/check evidence: `PCB/_review_led_readability/`.
- Original P4 qualification gates remain unchanged. No firmware, board layout,
  hardware or motion. Next: user schematic review, then part/interface qualification.

## 2026-10-08: P4 sheet-completion draft and independent reviews

- Completed the bounded source task using an electrical sole writer, independent
  embedded-interface and safety reviews, and coordinator verification. Backup:
  `PCB/AMR_Power_Safety_A/backup-before-sheet-completion-20261008-131900`;
  all 14 original files were SHA256-verified before editing.
- Sheets 01/02: refreshed main-clamp and fuse explanations without guessing
  ratings. Sheets 03/04: retained the approved hardwired emergency power paths
  and automatic power return unchanged. Sheet 05: reconciled four INA226 monitors,
  fixed addresses, Kelvin wiring and text. Sheet 06: reconciled protection/control
  wiring, provisional selections, no-connect options and explanations.
- Sheet 07: added common-anode panel LED sinks and auxiliary emergency-contact
  window/supply-validity/optical status draft; synchronized root interfaces and
  removed obsolete producerless optional stubs. J8.11 is protected panel 5V, NOT
  ground. Fault lamp is request-only, not a missing-controller watchdog.
- Mandatory future endpoints: PCB-C per-LED provisional 470-ohm resistors and
  a floating auxiliary NO-contact/10k EOL pair; PCB-B local 2.2k status pull-down
  and local receiver bias on J10.39. B/C are not yet designed or assembled.
- Final KiCad 9.0.6 root XML/ERC/PDF exports succeeded. ERC: 24 before, zero
  after, no exclusions added. Preservation checker: PASS, 159 -> 195 components,
  125 -> 135 nets, existing power groups preserved, all seven child interfaces
  matched, critical panel/control joins asserted, unique UUIDs and balanced files.
  Board/project/preferences/library-table identities remain unchanged.
- Reviewed all eight final PDF pages. Outputs: `PCB/_review_sheet_completion/`.
  Exact commands, task ownership and open gates are in
  `docs/agentic/work/pcb-a-sheet-completion-20261008.md`.
- Final harness (15 scenarios), static contracts, checker compilation and
  `git diff --check`: PASS. Context-memory identity check: FAIL/expected stale
  snapshot for 16 authorized changed sources; no blind hash rebaseline performed.
- Remaining qualification includes auxiliary OFF/brownout margins and optocoupler
  corners, contact wetting/ESD, actual battery/BMS/load limits, fuses, shunts,
  converters, relay/clamp dissipation and footprints/assembly. Orin carrier,
  display physical layer, reset endpoints and controller-loss behaviour remain
  open. Zero ERC does not establish those electrical or safety properties.
- No firmware, robot runtime, hardware tests, PCB placement/routing or fabrication
  release. Deferred firmware must enforce fresh UI permission after emergency
  release/reset before this architecture is operated. Review the draft first,
  then qualify parts/interfaces and complete B/C before layout release.

## 2026-10-08: Automatic power return and UI-only motion permission migration

- User approved emergency release restoring actuator power, with drive
  permission latched OFF in STM and arm permission OFF in Orin until fresh UI
  Enable. User confirms SO-101 does not move from power-up alone; retain a
  commissioning check. Firmware implementation explicitly deferred until boards.
- Confirmed KiCad closed/no lock. Fresh hash-verified backup of 14 project files:
  `PCB/AMR_Power_Safety_A/backup-before-auto-power-ui-20261008-083701`.
- Sheet 03: removed K4/start path; DRIVE_ESTOP_OK_POS now feeds R5 and L2.
  Sheet 04: removed K6/start path; ARM_ESTOP_OK_POS now feeds R12 and L3.
  Retained power inhibits and all load/measurement/suppression parts; inhibits
  are NOT UI Disable and do not assert automatically on STM reset/cable loss.
- Sheet 07: J9.5/.8 are no-connect reservations; reset pass-through retained.
  Root: removed four obsolete start ports and all ten root start-net segments.
  Updated root and affected driver/stop/permission/inhibit/connector text.
- `python PCB/_review_auto_power_ui/verify_migration.py`: PASS. Exact intended
  feed-net changes only, two disconnected J9 pins, only K4/K6 removed, all other
  values/net connectivity preserved, all seven root/child port sets match,
  unique UUIDs/balanced expressions. Only root/03/04/07 schematics changed.
- KiCad CLI `sch export netlist --format kicadxml`, `sch erc --format json`,
  and `sch export pdf` completed against the root before/after. Output directory:
  `PCB/_review_auto_power_ui`. ERC signatures are identical: 24 pre-existing
  findings, no new findings; NOT ERC-clean. Rendered root/drive/arm/connector
  pages reviewed: revised wiring/NC markers and notes visible, no new overlap.
- Architecture, connector/panel plans, planning pin map and hardware summaries
  aligned with these changes. PCB-B/C, emergency-status/reset conditioning,
  Orin carrier interface, controller-loss behaviour and GPIO defaults remain
  unfinished. No firmware/Orin software edits, PCB routing, hardware or motion.
- Source-only validation: `python agent_harness/software/validate_harness.py`,
  `python agent_harness/software/run_static_contract_checks.py` and
  `git diff --check` PASS. These checks do not establish electrical ratings,
  physical stopping or the required future firmware/Orin behaviour.

## 2026-10-08: Partial P3 schematic edit and review

- User closed KiCad and approved backup/direct edits. Confirmed no KiCad process
  or schematic lock before editing. Backup: sibling directory
  `backup-before-ui-controls-20261008-072841` under `PCB/AMR_Power_Safety_A`.
  All 14 copied project/library files matched source SHA-256 hashes before edits.
- Sheet 07: wired isolated local STM_RESET_CONTACT_A (J8.12 -> J10.31) and
  STM_RESET_CONTACT_B (J8.13 -> J10.32), removed four old no-connect markers and
  three obsolete spare text labels. No NRST, supply or ground connection added.
  This is a contact pass-through, NOT a completed STM reset circuit.
- Reserved J8.17/.18 emergency auxiliary pair with explicit text; kept NCs
  because auxiliary sensing/conditioning/open-wire detection are not designed.
  Updated J8/J9/J10/Orin notes and root architecture warning. Sheets 03/04
  distinguish UI motion disable from hardware power inhibit and flag legacy
  start/hold circuitry. J9.5/.8 and all old relay wiring remain electrically
  unchanged pending power-rearm/controller-loss decisions; do not bridge them.
- Review outputs: `PCB/_review_ui_controls/before.xml`, `after.xml`,
  `before-erc.json`, `after-erc.json`, `before.pdf`, `after.pdf`, and page images.
  KiCad 9 CLI full-root netlist, ERC and PDF exports completed successfully.
  Exact commands use `sch export netlist --format kicadxml`, `sch erc --format
  json`, and `sch export pdf` against the root schematic, with these output paths.
- `python PCB/_review_ui_controls/verify_migration.py`: PASS. Exact reset pairs
  verified; every other net name/membership and all component values/references
  unchanged. Only root/03/04/07 files changed; root/03/04 changes are text only.
  Object UUIDs unique per sheet and parentheses balanced.
- ERC: identical 24 pre-existing findings by sheet/type/severity/item UUID,
  not merely the same count. No additional findings; NOT an ERC-clean design.
  Viewed rendered root, drive, arm and connector pages: no obvious new overlap
  or clipped notes; reset labels readable in exported sheets.
- Normal command runner failed after exports with setup-refresh errors;
  approved elevated read-only comparison completed. No firmware, PCB routing,
  controller operation or hardware validation. Remaining design gates unchanged.

## 2026-10-08: Clean panel / UI motion architecture, documentation only

- Current decision source: PCB_CONTROL_ARCHITECTURE.md and connector draft P3.
  Main, mushroom, recessed STM Reset and Orin graceful shutdown/wake are the
  physical target. UI Drive/Arm Enable/Disable controls motion, not supply;
  arm stop retains torque. Hardware emergency interruption remains independent.
- Emergency auxiliary status to STM and Orin-side arm disable/cancellation are
  required. Fresh motion permission after startup/reset/emergency/fault clear;
  no old commands/trajectories resume. Power rearm and loss-of-controller
  response remain unqualified, including servo startup and dropped-load risks.
- P3 retires J9.5/.8 physical start requests; proposes J8.12/.13 -> J10.31/.32
  as a qualified STM reset contact pair and J8.17/.18 as emergency auxiliary
  contact pair. J10.19 remains conditioned status; J10.17/.18 remain power
  inhibits, not UI motion commands. No pin reuse has been applied to KiCad.
- Continue existing project and seven sheets. Next: agree power-rearm and
  controller-loss circuit, then revise Sheets 03/04 and Sheet 07/root together.
  Preserve pack/fuses/regulators/monitoring and power connectors. Do not bridge
  old latch circuits or start again from the old bare-STM project.
- Saved KiCad/PCB and firmware untouched; no hardware run or readiness claim.
  Older dated entries describe historical checkpoints, not current completion.
- Documentation validation: `python agent_harness/software/validate_harness.py`
  and `python agent_harness/software/run_static_contract_checks.py` both PASS.
  `git diff --check`, planning YAML parse/four-control assertions and core PCB
  document relative-link checks PASS. These checks do not validate the proposed
  relay topology, firmware state transitions, electrical ratings or hardware.
- Documentation validation: `python agent_harness/software/validate_harness.py`
  and `python agent_harness/software/run_static_contract_checks.py` both PASS.
  `git diff --check`, planning YAML parse/four-control assertions and core PCB
  document relative-link checks PASS. These checks do not validate the proposed
  relay topology, firmware state transitions, electrical ratings or hardware.

## 2026-09-29: Complete U9 wiring draft

- Saved U9 Value and power wiring now verified correct by full-root netlist:
  5/12 USB_5V, 6/11 HUB_SWITCH_OUT_POS with RSH4.1, 8 PACK_NEG.
- User approved normally ON; an STM reset returns a deliberately OFF hub ON,
  subject to valid supply and U9 faults. No OFF-state retention is required.
  Proposed interface changes USB_HUB_EN to active-high USB_HUB_OFF_REQ on
  unchanged J10.27, with Q6 gate pull-down. Not yet edited in KiCad or firmware.
- Complete manual draft is PCB_A_U9_USB_PROTECTION_WIRING.md: R42-R49,
  C30-C32 and Q6; approximate 6A/10ms provisional targets. R45 OVLO top
  resistance remains TBD pending actual hub and converter voltage limits.
  FLT receiver pull-up belongs to PCB-B local 3.3V, not PCB-A monitoring 3.3V.
  ITIMER and SPLYGD intentional NC in this draft. Support/control wiring pending.
- Corrected earlier latch-off shorthand: sustained overload actively limits
  current; thermal shutdown latches off. FLT is not a complete power-good signal.
  Transient suppression, discharge/backfeed, part ratings and assembly remain
  qualification gates; no fabrication/hardware approval. No schematic edited.

## 2026-09-27: USB protection candidate and assembly route

- Saved U9 placement verified: library and embedded symbol expose all twelve
  correct pin numbers/functions/types; exported netlist shows all unwired.
  Instance Value is currently '~' and library Value is empty; user to set both
  to TPS259480LYWPR. Next manual checkpoint is power wiring only: pins 5/12
  to USB_5V, pins 6/11 to HUB_SWITCH_OUT_POS (RSH4.1), pin 8 to PACK_NEG.
  Other pins remain pending support/control circuitry, not intentional NCs.
  Keep footprint unassigned and protection-incomplete warning in place.
- User intends professional assembly through PCB Power, Ahmedabad. Their
  published assembly capabilities include BGA/QFN and X-ray inspection;
  exact TPS259480LYWPR / YWP0012A PowerWCSP sourcing, land pattern and
  assembly acceptance still require their confirmation. No vendor contacted.
- Proceed provisionally with TPS259480LYWPR as U9 for schematic development,
  not purchasing/fabrication approval. Preserve the existing RSH4/U8 telemetry.
  Current threshold, inrush, OVLO/UVLO, STM reset/default behavior and powered-off
  interface safety remain open. Do not equate the 8 A supply target with a
  validated hub current limit or claim upstream USB backfeed is eliminated.
- Next manual checkpoint: create TPS259480LYWPR in AMR_Power library and
  place U9 on Sheet 06 without wiring. TI datasheet Rev D pin mapping:
  1 EN/UVLO, 2 OVLO, 3 SPLYGD, 4 active-low FLT, 5/12 IN, 6/11 OUT,
  7 DVDT, 8 GND, 9 ILM, 10 ITIMER. Keep all twelve pins individually visible.
  Footprint pending exact TI YWP0012A validation; no generic BGA substitute.
- Sources: https://www.ti.com/lit/ds/symlink/tps25948.pdf and
  https://www.pcbpower.com/pcbassembly . No schematic edited externally.

## 2026-09-26: Resume monitoring additions, then protection

- Root integration verified in the latest saved full-root netlist: all seven
  new Regulators Logic Output pins and six Current Monitoring Input pins
  are present. Four Orin/USB Kelvin paths connect RSH3/RSH4 to R36-R39;
  ORIN_PWR_POS connects RSH3.4, TP10, R40 and J4.1; HUB_5V_PROT connects
  RSH4.4, R41 and J6.1. U5 output reaches J10.1 and U6 output reaches J8.1
  on separate protected nets. Root wiring checkpoint is complete, superseding
  the pending-root notes below. USB protection source gap remains intentional.
  Next work: select/implement high-current USB protection and resolve remaining
  provisional converter/shunt/auxiliary interfaces, then full ERC and design
  review before PCB layout. Netlist export only; no hardware approval.
- Latest saved-file follow-up: U5/U6 outputs are now separate nets,
  PCB_B_5V_PROT and PANEL_5V_PROT. Both FAULT pin 4 no-connect markers
  are correctly placed; R34 now specifies 37.4k 1%. SW1 is removed and
  the USB protection gap is explicitly marked TBD / do not bridge.
  AMR_Power project library is present with the six-pin TPS2553DBVR-1.
  RSH3/RSH4 and the small protection blocks are now placed and wired;
  this supersedes the earlier unimplemented-status checkpoint below.
- Next manual checkpoint: add seven missing Output sheet pins to the
  Regulators Logic root symbol: PCB_B_5V_PROT, PANEL_5V_PROT,
  HUB_5V_PROT, ORIN_SHUNT_KELVIN_P/N, USB_HUB_SHUNT_KELVIN_P/N.
  Then add six monitoring Inputs (four Kelvin plus ORIN_PWR_POS and
  HUB_5V_PROT) and connect root nets to monitoring and connectors.
  Current netlist still shows these inter-sheet paths disconnected.
  Netlist export passed; this is not a full ERC or hardware approval.
- User requested all remaining Sheet 06 instructions in one batch. U7/U8
  ALERT no-connect markers are saved at the correct pin endpoints.
  Sheet 06 additions remain unimplemented in the saved schematic.
- Batch plan: RSH3/RSH4 use Device:R_Shunt, with ohms/power/footprint TBD
  pending selection. Pin 1 upstream power, pin 4 downstream power, pin 2
  upstream Kelvin P and pin 3 downstream Kelvin N (checked installed library).
  MOD2.3 -> local ORIN_CONV_OUT_POS -> RSH3.1; RSH3.4 -> ORIN_PWR_POS
  and move TP10 to that load-side rail. RSH3.2/.3 -> hierarchical Outputs
  ORIN_SHUNT_KELVIN_P/N. Any required future Orin output protection must
  be coordinated in this path before hardware approval.
- USB: MOD3.3/TP14 remain USB_5V. Planned protected-switch output is local
  HUB_SWITCH_OUT_POS -> RSH4.1; RSH4.4 -> HUB_5V_PROT hierarchical Output;
  RSH4.2/.3 -> USB_HUB_SHUNT_KELVIN_P/N hierarchical Outputs. Leave the
  switch gap explicitly unresolved; never bridge USB_5V to the protected output.
- Small protection blocks: U5/U6 TPS2553DBVR-1 (custom symbol needed, DBV
  mapping 1 IN, 2 GND, 3 EN, 4 FAULT, 5 ILIM, 6 OUT). Both IN/EN=LOGIC_5V,
  GND=PACK_NEG, FAULT unused/NC. U5 ILIM -> R32 26.1k 1% -> PACK_NEG;
  U6 ILIM -> R34 37.4k 1% -> PACK_NEG. C20/C22 input bypass 1uF 10V X7R;
  C21/C23 output bypass 10uF 10V X7R, all provisional. U5 OUT -> PCB_B_5V_PROT
  /TP19; U6 OUT -> PANEL_5V_PROT/TP20. Approximate 1A/0.7A limit targets
  still require startup, supply coordination, voltage-drop and thermal checks.
- Sync Sheet 05/06 root pins and connect new sense interfaces and protected
  outputs to their actual consumers. All power/shunt ratings, high-current hub
  switch implementation, Orin protection selection, panel drivers and safe
  controller-loss/restart behavior remain open. No fabrication/energization
  approval or full ERC pass is implied; no KiCad file was edited externally.
- Saved Sheet 05 review at 02:57:54: R40/C28 and R41/C29 correctly filter
  ORIN_PWR_POS and HUB_5V_PROT into U7/U8 VBUS pin 8; capacitors return to
  PACK_NEG (reversed capacitor pin numbers are fine for ceramic parts).
  Both new rail labels are hierarchical Inputs. Supply/address/I2C and
  differential inputs remain correct. Source connections through root are
  still pending; do not claim measurements are complete end-to-end.
- Proposed next simplification: use I2C polling for new Orin/hub telemetry,
  leave U7/U8 ALERT pin 3 intentionally unused (manual no-connect markers).
  Retain U1/U2 alerts and the separate planned USB_HUB_FAULT_N protection
  feedback. No new connector pins/pull-ups for these two monitor alerts.
  Polling is not fast autonomous fault protection. User completion pending.
- Saved Sheet 05 review at 02:48:10: R36-R39/C26-C27 form the correct
  differential filters into U7/U8 pins 10/9; four Kelvin hierarchical labels
  are Inputs. U7/U8 supply, addresses and shared I2C remain connected.
  User-added TP15/TP16 are hub P/N, TP17/TP18 Orin P/N, correctly on the
  source sides of the filters. Keep these references; supersede earlier
  proposed protection test-point allocations and allocate unused ones later.
- Next manual checkpoint: R40/C28 for U7 VBUS from ORIN_PWR_POS and R41/C29
  for U8 VBUS from HUB_5V_PROT. Series resistors 1 kOhm 1% 0.5 W and capacitors
  100 nF 50 V X7R are provisional starting values matching existing VBUS
  topology, not comprehensive overvoltage protection. Account for sense-input
  loading error during accuracy validation. New rail labels are hierarchical
  Inputs; capacitors return to PACK_NEG. Root integration and final load-side
  placement after the new shunts are pending; alerts remain unresolved.
- Following user-approved simplification, JP1-JP4 are removed and U1/U2
  retain 0x40/0x41 through fixed address wiring; U7/U8 use 0x44/0x45.
  Prior netlist review confirmed all four monitors share SDA/SCL. This
  supersedes earlier jumper-retention guidance; do not restore the jumpers.
- Next manual checkpoint: add differential shunt-input filters on Sheet 05.
  Reserve R36/R37 (Orin) and R38/R39 (hub), each 10 ohm 1%, plus C26/C27,
  each 100 nF 50 V X7R, provisional. R32-R35/C20-C23 remain reserved for
  protection. Capacitors bridge filtered IN+ and IN-, not PACK_NEG.
  Add hierarchical Input labels ORIN_SHUNT_KELVIN_P/N and
  USB_HUB_SHUNT_KELVIN_P/N on the source sides of the paired resistors.
  Root/Sheet 06 shunt connections, VBUS filters and alerts remain pending;
  these additions are instructions, not yet verified user edits.
- Review at saved Sheet 05 timestamp 02:29:15: supply and address connectivity
  verified in the full-root exported netlist. U7 A1=LOGIC_3V3/A0=PACK_NEG
  selects 0x44; U8 A1/A0=LOGIC_3V3 selects 0x45. Next manual step: connect
  U7/U8 pin 4 to existing I2C_SDA and pin 5 to existing I2C_SCL with local
  labels. Reuse R24/R25; no extra pull-ups or root ports. Sense and alert
  pins remain pending. This is connectivity review, not a full ERC pass.
- Review at saved Sheet 05 timestamp 02:27:30: U7/U8 VS and C24/C25 supply
  sides now join LOGIC_3V3; both monitor GND pins and capacitor return sides
  join PACK_NEG. Supply wiring passes this netlist checkpoint. U7/U8 A0/A1
  are still unconnected. Next manual step is ONLY these four address wires;
  I2C and measurement inputs remain pending.
- Review at saved Sheet 05 timestamp 02:25:14: U7/U8 and C24/C25 references
  and descriptions corrected. Each capacitor is wired across its monitor's
  VS/GND pins (capacitor pins reversed from guidance, electrically equivalent
  for these unpolarized parts). These are still isolated local nets: neither
  monitor VS/GND is joined to LOGIC_3V3/PACK_NEG, and all A0/A1 pins remain
  unconnected in the exported full-root netlist. Next checkpoint is supply
  labels and address straps, not I2C yet. No full ERC or hardware validation.
- Placement review of saved Sheet 05 at 02:21:55 on 2026-09-26: both new
  INA226s and two 100 nF capacitors are present, but auto-assigned references
  are U5/U6 and C20/C21 rather than the reserved plan's U7/U8 and C24/C25.
  Capacitor descriptions still say PACK_VBUS_FILTER. Next manual correction:
  rename only these four new symbols and set monitor-decoupling descriptions,
  then wire supply/ground and proposed address straps. Do not reannotate all.
- User requested step-by-step continuation after the sheet-explanation pass.
  Saved main schematics inspected at the 2026-09-25 04:09 checkpoint; new
  monitoring/protection ICs are not present. Text completeness is not an ERC pass.
- Work order: add Orin and hub INA226 channels on Sheet 05; add their shunts
  and sense boundaries on Sheet 06; complete PCB-B/panel protection, hub switching
  and Orin output-protection review; then integrate root/connectors and validate.
  Preserve the required controller-loss and fresh-enable safety closure.
- First manual placement checkpoint: U7 Orin INA226 and U8 hub INA226,
  with C24/C25 local 100 nF ceramic bypass capacitors. These references were
  unused in saved files. Keep U5/U6 and C20-C23 reserved for the earlier
  PCB-B/panel protection proposal; do not reannotate existing components.
- Proposed addresses: U7 0x44 (A1=LOGIC_3V3, A0=PACK_NEG), U8 0x45
  (A1=LOGIC_3V3, A0=LOGIC_3V3), using simple supply/ground straps; confirm no
  conflicts with the final shared bus. Existing U1/U2 remain 0x40/0x41.
- This is a placement plan, not a report of completed user edits. Start with
  these four symbols only; shunt selection, sense filters, alert strategy and
  all new wiring are pending. No schematic was externally edited.

## 2026-09-25: Explanation notes first; extra monitoring deferred

- Current user-directed order: finish explanatory text for all schematic sheets
  before resuming circuit additions. Current focus is Sheet 06 Regulators / Logic;
  Sheet 07 connector explanations follow. Text placement is manual and completion
  of every note has not been verified.
- After the text pass, add dedicated Orin and powered-USB-hub current, voltage
  and power measurement channels on PCB-A. Retain existing system/arm channels
  and the two planned individual motor-current sensors on PCB-B.
- No separate panel or logic current sensors for Rev A; retain their voltage
  monitoring and protection. Their loads remain included in the system reading.
- Proposed implementation for later review: two additional INA226 channels on
  Sheet 05, with shunts in Sheet 06's Orin output and protected hub output paths.
  Measure voltage at the load side. Output measurements exclude converter losses
  and are already included in the system total; do not add them to that total.
- Shunt values, voltage drop, thermal/transient ratings, addresses, optional alert
  routing, supply budget, connector/root changes and firmware remain to be designed.
  These channels are not yet implemented. Update the wider plans when resuming.
- This checkpoint only records the requested follow-up and work order; no KiCad
  files, firmware, runtime or hardware were changed.

## 2026-09-25: Approved scope simplification; manual KiCad cleanup next

- Current baseline: [Revision-A simplification plan](PCB_A_REV_A_SIMPLIFICATION_PLAN.md).
  Supersedes older pending STM shutdown proposals and immediate-next-step notes.
- STM normally stays powered with main; no STM button/latch/request/ack. PCB-B
  and panel retain autonomous protection. USB retains UI switching; separate
  USB PGOOD and duplicate digital main/drive/arm rail-status circuits are deferred.
- Connector plan is draft P2, with no pin renumbering: J8.12/.13 and J10.31/.32
  become spare; J10.33 STM_ALIVE stays reserved for safety review. Do not assume
  that heartbeat or NRST provides a safe actuator interlock.
- Saved 01:37 review supersedes older 01:11 findings: J10.32 text was corrected
  to STM_SHUTDOWN_ACK and pins 31-35 are detached text. Root child pins match
  all seven sheet interfaces. MAIN_SW_CMD_POS still lacked its root connection
  in that saved version. A newer root autosave exists; Save All before review.
- Earlier full-root ERC reported 59 errors/2 warnings, including incomplete
  circuits/reservations. That is historical electrical evidence, not a fresh
  pass for this documentation change. U3's verified net topology is not proof
  of component/thermal qualification. Do not mark the board ready for layout.
- Safety closure retained: Q3/Q5 pull-downs do not assert inhibit on STM loss;
  self-hold does not prove held-Enable anti-restart; firmware enable_cmd starts
  true and fault-clear can re-enable from a still-asserted command. No firmware
  changed; no live behavior was tested in this session.
- Next manual edit: remove only obsolete STM shutdown reservations at J8/J10,
  save and review, then reconcile deferred status/USB_PGOOD interfaces. Keep
  Sheet 06 circuits unchanged until selecting autonomous protection. U5/
  TPS2553DBVR-1 is a candidate discussion, not a committed part or placement.
- Documentation only; no .kicad_sch/.kicad_pcb/.kicad_pro, firmware or hardware edits.
- Validation: `python agent_harness/software/validate_harness.py` PASS;
  `python agent_harness/software/run_static_contract_checks.py` PASS;
  `git diff --check` PASS for tracked changes; pin-map YAML parse and assertions
  for normally-on STM, removed button and retained UI-only USB control PASS.
  Before/after SHA-256 comparison of 11 KiCad project/schematic/PCB files
  (including the root autosave) found no changes. No electrical ERC rerun,
  firmware build/flash, runtime or hardware test was performed for this doc update.

Older dated checkpoints below are historical; current baseline and draft P2
take precedence where previous status tables or future tasks conflict.

## 2026-09-25: J10 follow-up check, saved 01:11

- Re-exported child netlist: assigned pins 1-30 and 36-38 match draft P1.
  Pins 31-35 and 39-40 remain electrically unassigned. Existing hierarchical
  label directions and local PANEL_DATA_A/B pass-through are correct.
- New floating electrical labels appear beside shutdown pins 31-35, without
  joining wires. The right-side label beside pin 32 incorrectly says STM_ALIVE
  (duplicate of pin 33); intended reservation is STM_SHUTDOWN_ACK. Replace all
  five floating electrical labels with ordinary text while circuit design is
  pending; do not connect these reservations merely to satisfy ERC.
- Earlier corrections now confirmed: J11 no longer has a named ground net;
  J7/J11 are DNP=yes. J8 LED/button-return TBD entries are ordinary text.
- No schematic edited and no full ERC/hardware qualification performed.

## 2026-09-25: Saved connector update reviewed

- J5 absent; J10 correctly renamed PCB_B_POWER_CONTROL and changed to
  Conn_02x20_Odd_Even. All 33 named J10 pin connections match draft P1;
  31-35 and 39-40 have no named nets. J8.3/J10.23 PANEL_DATA_A and
  J8.4/J10.24 PANEL_DATA_B join correctly. J9 pin mapping and hierarchical
  directions match the plan; protected-rail hierarchy directions corrected.
- Remaining corrections: J11.2 STILL joins PACK_NEG; remove its wire/label.
  J7/J11 still DNP=no. J8.11 'LED return TBD' and J8.13 'Button reference, TBD'
  are electrical net labels, not text notes; replace with detached text and
  leave these reserved pins unwired. Other planned source/driver/status labels
  are electrically attached but their supporting circuits remain absent; mark
  as unimplemented draft reservations, not completed functional circuits.
- J10 shutdown pins are not joined to J8.12; intentional pending handshake
  design, do not bridge automatically. Root Connectors symbol still has zero
  sheet pins; integration is pending. No full ERC or hardware validation.
- Child XML export succeeded despite sandbox preferences warnings; scripted
  comparison found no mismatched named J10 nets. No schematic edited externally.

## 2026-09-24: Temporary J10 pin numbers issued

- User requested provisional numbers. Connector plan now defines draft P1:
  40-pin Conn_02x20_Odd_Even, J10 PCB_B_POWER_CONTROL. Pins 1/2 are protected
  logic power/load return; remaining allocation covers telemetry, inhibits,
  status, panel pass-through, hub control/feedback and proposed shutdown/health
  interfaces, with 39/40 spare. Old 30-pin numbered lists are superseded.
- New USB/shutdown/health names are planning reservations, not implemented
  circuitry or approved shutdown behavior. Use text only until designed.
- No schematic edited. User must replace the symbol and check every printed
  pin number before wiring; physical connector/contact ratings remain TBD.

## 2026-09-24: Sheet 07 labels reviewed after J5 removal

- Saved child netlist confirms J5 removed; J10 remains PCB_B_CONTROL with the
  30-pin placeholder. Rename value to PCB_B_POWER_CONTROL; final pinout TBD.
- Confirmed J2.1 DRIVE_SW_POS, J3.1 ARM_PWR_OUT_POS, J4.1 ORIN_PWR_POS and
  their pin-2 PACK_NEG returns. J6.1/J7.1 carry planned HUB_5V_PROT/AUX_5V_PROT
  names, but protection/switching circuits are still absent. Their hierarchical
  directions should be Input for the planned Sheet 06 source, not Output.
- Correction required: J11.2 is connected to PACK_NEG. Remove its wire/label;
  neither Orin carrier-button pin is assigned. J7/J11 still DNP=no: mark DNP.
- Root Connectors sheet still has no sheet pins; child labels alone do not
  connect to other sheets. J8/J9/J10 remain unwired. Do not wire J10 using the
  superseded 30-pin signal-only reservation.
- Child XML export succeeded despite sandbox KiCad preferences warnings. This
  was saved-file/netlist inspection, not full ERC or hardware qualification.
  No schematic edited externally.

## 2026-09-24: Approved J5 into J10 consolidation

- User approved merging former J5 logic supply/load return into J10, renamed
  PCB_B_POWER_CONTROL. J2 stays separate for drive power. Plans/specs/pin-map
  metadata aligned; no change to power allowance or upstream protection needs.
- Dedicated PCB_B_5V_PROT/load-return contacts must be added to the final J10
  pinout; existing signal references remain separate allocations on common ground.
  The old 30-position table is now historical, not instructions for wiring.
- Next manual schematic update: retire J5 without renumbering other connectors;
  rename J10, leave its wiring/pin count pending the full USB/shutdown/power
  signal budget. No exact connector selected; no hot-plug assumed.
- No schematic edited: saved J5/J10 symbols and active KiCad/autosave files
  are intentionally untouched. Older log entries below retain original names.

## 2026-09-24: Sheet 07 connector placement checked

- Saved Sheet 07 now contains J2-J11 with the planned values and generic
  symbols. Power connectors are on the left, panel/control connectors right.
  No wires or hierarchical labels yet. Earlier empty-sheet checkpoints are
  historical; no electrical/ERC verification is implied by this placement check.
- J7 and reserved J11 currently have DNP=no; mark these unpopulated reservations
  DNP before proceeding. J8/J9/J10 sizes remain provisional.
- Next manual step: J2 pin 1 to hierarchical Input DRIVE_SW_POS, J3 pin 1 to
  hierarchical Input ARM_PWR_OUT_POS; join their pin 2 returns to PACK_NEG with
  one hierarchical Input label. Keep other connectors unwired for now; import
  Sheet 07 root pins and wire the parent connections in a subsequent step.
- No schematic was externally edited.

## 2026-09-24: PCB-C plan and documentation alignment

- Created PCB_C_OPERATOR_PANEL_PLAN.md as the panel planning baseline: board
  responsibilities, six confirmed controls, indicators, manufacturer PCB-terminal
  main/mushroom mounting approach, interface domains, power-budget gates and
  KiCad/qualification sequence. Exact parts and outline remain unselected.
- Aligned requirements, connector plan, PCB-A plan/budget, hardware specs/wiring,
  pin-map planning metadata, physical architecture and project tracker. Legacy
  Nano/direct-load switch drawings are explicitly historical, not PCB wiring.
- Shutdown/reset proposals remain unapproved; whole-panel combined connector
  remains open. No PCB-C schematic created, no PCB-A schematic/firmware changed.
- Older checkpoints below are history. Use current PCB-C plan and connector
  decision register for implementation, not earlier optional-switch statements.
- Checks passed: `python agent_harness/software/validate_harness.py`,
  `python agent_harness/software/run_static_contract_checks.py`, pin-map YAML
  parsing and panel-decision assertions, and tracked `git diff --check`.
  No simulation, firmware build/flash, KiCad ERC/DRC or hardware validation was
  run for this documentation-only update.

## 2026-09-24: Candidate PCB-C panel and LED allocation

- User wants PCB-C planned if panel component count justifies it. Added its
  conditional scope and LED allocation to the connector plan and requirements.
- Visible main/drive/arm/E-stop/fault indicators go on PCB-C/the panel; PCB-A
  retains power/safety circuitry, hardware status drivers and service LEDs.
  Display data remains STM-owned. No additional panel MCU assumed.
- E-stop indication requires its own reliable source; combined NC permission
  returns cannot distinguish E-stop from the individual Disable buttons.
- No schematic or firmware edits. Panel mechanics, LED current budget, exact
  components and single whole-panel versus separate safety connector remain
  open. Existing shutdown/reset proposals remain proposals.

## 2026-09-24: Follow-up switch decisions

- User selected separate physical NC Drive/Arm Disable buttons, no physical
  USB service switch (UI only), and one display/UI connector to PCB-A with
  internal data pass-through to PCB-B. J9 safety harness stays separate under
  the display/UI-only interpretation; confirm before any all-panel merger.
- Added proposals, not approvals: momentary STM power request plus hardware
  latch/safe shutdown acknowledgement; separate Orin graceful power request
  and carrier-qualified wake path; guarded UI fault reset with no re-enable.
- Switch hardware means physical parts and mounting, not a mandatory PCB-C.
  A passive panel interconnect PCB is optional pending mechanical layout.
- Add a held/stuck-Enable anti-restart review to the hardwired latch checks.
  Disable contacts can be series wired in the panel without extra J9 pins;
  independent cause indication requires additional contact/status design.
- No schematic, firmware or hardware actions. Older entries below are history;
  use the current decision register in PCB_A_CONNECTOR_PLAN.md before wiring.

## 2026-09-24: USB switch decision and panel decisions checkpoint

- User approved planning a protected electronic hub-power switch on PCB-A,
  with a guarded PCB-B/STM UI request. USB remains powered during E-stop;
  cycling is a safe-stopped maintenance operation, never automatic recovery
  into motion. J7 remains independent/spare; audio is intended via the hub.
- Updated connector plan, requirements, KiCad plan and power budget. The
  connector plan now holds the switch decision register: physical subsystem
  Disable buttons versus UI-only normal disable; optional USB service/reset
  buttons; STM/Orin shutdown implementation; exact switch parts; panel routing.
- Old J8/J10 reservations are provisional and must be reconciled with direct
  PCB-B panel routing and hub control/feedback before wiring. No GPIO selected.
- No schematic/PCB/firmware edits or hardware actions in this checkpoint.
  Next: close operator-control choices, then design the switch/protection and
  interfaces; do not treat the new power net label as an implemented circuit.
- Source-only checks passed: `python agent_harness/software/validate_harness.py`,
  `python agent_harness/software/run_static_contract_checks.py`, and
  `git -c safe.directory=D:/Kartik/Projects/AMR diff --check` for tracked changes.
  These checks do not validate the new electrical circuit or hardware behavior.

## Purpose

This file is the durable handoff record for the step-by-step PCB-A KiCad build.
Update it whenever a schematic sheet, interface, component choice, net name,
footprint, calculation, review result, or validation status changes.

Use these files with this log:

- `PCB/PCB_C_OPERATOR_PANEL_PLAN.md`: current panel controls, LEDs, mounting,
  interfaces and unresolved decisions for the planned third board.
- `PCB/AMR_PCB_DEVELOPMENT_REQUIREMENTS.md`: electrical and safety requirements.
- `PCB/PCB_A_CONNECTOR_PLAN.md`: current root review and Sheet 07 connector
  placement/pin reservations; distinguishes existing nets from proposed circuits.
- `PCB/PCB_A_POWER_SAFETY_KICAD_PLAN.md`: intended hierarchy, placement zones,
  routing order, and preliminary design rules.
- `docs/hardware/pin_map.yaml`: authoritative AMR power and STM pin contracts.
- `docs/hardware/wiring_schematic.md`: current system wiring intent.

## Actual KiCad Project

- Project directory:
  `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/`
- Project file:
  `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro`
- Root schematic:
  `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch`
- PCB file:
  `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb`

Do not externally modify schematic files while KiCad has the project open. The
presence of `~AMR_Power_Safety_A.kicad_sch.lck` means the schematic editor is
currently using the project. KiCad autosave and backup files are recovery
artifacts, not design source files.

## Confirmed System Baseline

- One SO-101 arm, nominal 7.4 V, supplied at a provisional regulated 7.5 V.
- 4S LiFePO4 battery, nominal 12.8 V and 18 Ah, with XT60 robot-discharge
  connector. The probable exact pack model and unverified BMS ratings remain
  documented in the requirements baseline.
- Jetson Orin NX is the intended final on-robot compute platform.
- PCB-A integrates protected battery entry, master power switching, branch
  fuses, drive and arm safety switching, voltage/current monitoring, the 5 V
  logic regulator, status indication, and board/harness interfaces.
- REES52 XL4016E1 is the provisional 7.5 V arm-converter module and must be
  mechanically supported on PCB-A for the first prototype unless replaced by a
  reviewed integrated stage.
- LM2596S is intended as an on-board 5 V logic/sensor regulator stage.
- The Orin converter remains `TBD-SELECT`; XL4016E1 and LM2596S are buck-only
  and cannot generate a 19 V reference-carrier input from the 12.8 V battery.
- Hardware e-stop drops drive and arm actuator power without firmware. Compute,
  STM logic, and monitoring remain powered while the main switch is on.
- Drive and arm have independent manual enables and must not automatically
  re-energize after e-stop release or a power cycle.
- Current visibility uses separate INA226 channels for total pack and arm-bus
  voltage/current/power, with external four-terminal shunts and Kelvin sensing.
- The STM on PCB-B is the telemetry aggregator for a future graphical operator
  display. Hardwired main/e-stop/drive/arm/fault LEDs remain independent of the
  display and its communications link.
- PCB-A supplies conditioned system-bus, drive-bus, 5 V and 3.3 V health
  signals to PCB-B; pre-relay arm sensing is deferred (TP7/manual check plus
  post-relay INA226). Orin output sense/power-good is reserved until
  the exact converter is selected.
- Fuse values are provisional until BMS, wire, connector, relay, inrush,
  current, and thermal evidence is available.

## Current KiCad Checkpoint

### Latest checkpoint: device budget and saved Sheet 06 review, 2026-09-24

This checkpoint supersedes the older Sheet 06 status and immediate-work list below.

Latest root recheck (after importing Sheet 06 pins): the three earlier root
findings are resolved. All 12 regulator interfaces are present; root SDA is
Bidirectional and SCL Input; ARM_7V5_UNSW_POS spelling matches the child.
Full-root XML netlist confirms F4->MOD1, F6->MOD2, F7->U3, F8->MOD3,
MOD1 output->K5 input, U4 3.3 V->both INA226 supplies, and a shared PACK_NEG
including all regulator returns. This supersedes the earlier isolated-Sheet-06
finding below. External power outputs, sense/status/control and I2C interfaces
still need Sheet 07 completion. No full ERC clearance, physical ratings approval
or hardware verification is implied. No schematic was externally edited.

Root/Sheet 07 review after test-point cleanup: TP7-TP11 now have their intended
names. Pack/arm shunt and VBUS nets are connected to Sheet 05 in the full-root
XML netlist, but Sheet 06's root symbol still has zero pins and its rails and
PACK_NEG remain isolated from the other sheets. Current Monitoring root SDA/SCL
pins still incorrectly say Output (children already Bidirectional/Input).
Arm Safety root pin ARM_7v5_UNSW_POS mismatches uppercase child ARM_7V5_UNSW_POS.
Sheet 07 remains empty. New PCB_A_CONNECTOR_PLAN.md reserves J2-J7 power
outputs, J8 panel UI, J9 hardwired panel switches, J10 PCB-B control, and
conditional J11 Orin button interface. Place logical symbols without footprints;
protected output and status/LED conditioning nets are proposed, NOT wired or
safe merely by naming. The connector plan records required interface circuitry
and the remaining root integration work. No schematic was externally edited.

Newest saved review: MOD3 interface wiring is complete at the provisional
block level. XML netlist confirms USB_AUX_FUSED_POS -> MOD3.1 and USB_5V ->
MOD3.3/TP14.1; the labels are hierarchical Input and Output respectively.
TP14 is named TP_USB_5V and the provisional USB converter note is present.
Ground pins were verified in the preceding review. Both 5 V/3.3 V sense
outputs remain correctly connected. Next immediate cleanup: rename TP7-TP11
to TP_ARM_7V5, TP_LOGIC_5V, TP_MON_3V3, TP_ORIN_PWR and TP_GND respectively.
Then integrate Sheet 06 interfaces in the root and design protected external
outputs on Sheet 07. MOD2/MOD3 part selection, module-required capacitance,
protection/EN/PGOOD details, F8 rating/population, footprints, thermal review
and full-root ERC are still open; Sheet 06 is not fabrication-ready.

Latest follow-up: both divider outputs are now named and verified in the saved
XML netlist. `LOGIC_5V_SENSE_DIV` contains R28.2/R29.1/C18.1/TP12.1;
`MON_3V3_SENSE_DIV` contains R30.2/R31.1/C19.1/TP13.1. Both hierarchical
labels have Output shape. Supply and PACK_NEG connections are correct.
The divider wiring/label steps below are complete; full-root ERC is still pending.
Next placement-only step: MOD3 using Connector_Generic:Conn_01x04 as a
provisional USB converter boundary (5 V / 8 A design target, not a qualified
part) and TP14 as TP_USB_5V. Leave footprints unassigned. Logical provisional
pins will be 1 IN+, 2 IN-, 3 OUT+, 4 OUT-; physical mapping and common-ground
compatibility must be checked against the selected module before layout.
No schematic was externally edited.

Subsequent MOD3 review: MOD3 and TP14 are now placed, with the correct
Conn_01x04 symbol and `USB 5V 8A CONVERTER - TBD-SELECT` value; footprints
are blank. Pins 2 and 4 are on PACK_NEG. Raw wire endpoints confirm pin 3
is connected to TP14; pin 1 has a wire stub. The two positive nets still lack
labels. Next: hierarchical Input USB_AUX_FUSED_POS on pin 1's wire and
hierarchical Output USB_5V on pin 3/TP14's wire. Rename TP14 Value from
TestPoint to TP_USB_5V and add the MOD3 provisional-interface note (5 V/8 A
target; verify selected module pinout/common ground/thermal capacity). The
existing note near MOD2 applies to Orin, not MOD3. USB output protection,
converter selection and root integration remain pending.

- New design record: `PCB/PCB_A_DEVICE_POWER_BUDGET.md`. Logic allocation
  1.28 A at 5 V (2 A converter target); independent USB allocation 4.60 A at
  5 V (8 A target including 2 A audio reserve and 3.4 A spare capacity);
  Orin assembly allocation 63 W (75 W continuous target).
  These are allowances, not measurements or qualified supply ratings.
- Saved Sheet 06 XML netlist export succeeded. U3.2/D10.K/L4.1 form
  LM2596_SW; L4.2/U3.4/C14/C15 feed LOGIC_5V. U4 input/enable/output and
  C16/C17 form the expected 3.3 V supply. MOD1/MOD2 power boundaries and
  TP7-TP11 are connected as previously instructed.
- The user's actual placed references are R28/R29/C18/TP12 for 5 V and
  R30/R31/C19/TP13 for 3.3 V. Follow-up saved-file review confirms both
  divider/filter blocks are now physically wired: supply/ground nets appear in
  the XML netlist, and raw schematic wire endpoints, symbol pin positions and
  junctions confirm each midpoint connects its two resistors, capacitor and
  test point. The two midpoint hierarchical labels are still missing. Do not
  infer missing midpoint wiring solely from this export omitting unnamed nets.
  Preserve these references; the older proposed list used different numbering.
- Next: LOGIC_5V -> R28 47k -> LOGIC_5V_SENSE_DIV; R29 10k and C18
  100nF from sense node to PACK_NEG; TP12 on sense node. Repeat with
  LOGIC_3V3 -> R30 -> MON_3V3_SENSE_DIV, R31/C19 to ground and TP13.
  Both sense labels are hierarchical Outputs; PCB-B ADC/protection remains TBD.
- Immediate next action after that follow-up: add `LOGIC_5V_SENSE_DIV` at
  the TP12 midpoint and `MON_3V3_SENSE_DIV` at the TP13 midpoint, both
  hierarchical Output labels. No need to redraw the existing divider wires.
- Pre-relay 7.5 V divider is now deferred. Use TP7 for manual regulator checks
  and U2 INA226 for post-relay arm voltage/current/power. Earlier baseline
  references to adding this divider are superseded by this decision.
- Proposed MOD3 USB converter boundary is NOT drawn. F8 currently remains
  DNP. Plan USB_AUX_FUSED_POS -> converter -> USB_5V -> protected hub output.
- TP7-TP11 retain generic TestPoint values. Rename when convenient. MOD1
  physical pin mapping and MOD2 voltage/EN/PGOOD remain provisional/TBD.
- No schematic was externally edited (KiCad lock present). No new full-root
  ERC, firmware build, hardware test or fuse-rating approval was performed.

Recorded state reviewed through 2026-09-24. The most recent circuit-level ERC
and netlist results remain those captured during the individual KiCad sheet
reviews; this documentation update did not modify or re-run the schematics.

- [x] New PCB-A KiCad project created.
- [x] Root schematic created as page 1.
- [x] Seven child sheets created under the root.
- [x] Sheet names, filenames, and page numbers are linked correctly.
- [ ] Root-level sheet pins and inter-sheet nets fully defined; Pack Entry and
  Branch Fuses interfaces are already imported and connected where applicable.
- [x] J1 battery-entry connector placed on `01_pack_entry.kicad_sch`.
- [x] J1 nets labelled `PACK_RAW_POS` and `PACK_NEG`.
- [x] F1 main-fuse symbol placed with provisional 30 A MIDI value and no footprint.
- [x] F1 wired horizontally from `PACK_RAW_POS` to `PACK_FUSED_POS`.
- [x] F2 wired horizontally from `PACK_FUSED_POS` to `MAIN_CTRL_FUSED_POS`.
- [x] Master normally-open power-contact placeholder wired from
  `PACK_FUSED_POS` to `MASTER_CONTACT_OUT_POS`.
- [x] Master-contact placeholder reference corrected from `SW1` to `K1`.
- [x] RSH1 four-terminal pack-shunt symbol placed and oriented horizontally.
- [x] RSH1 load and Kelvin nets connected.
- [x] ERC run during sheet reviews; remaining violations are tracked as
  expected unconnected downstream or placement-only pins until later sheets are wired.
- [ ] Footprints assigned.
- [ ] PCB outline or placement started.

The following table records an earlier checkpoint and is superseded by the
2026-09-25 entry at the top. It is retained as build history, not current status.

| Page | Sheet name | File | Historical status | Historical next action |
| ---: | --- | --- | --- | --- |
| 1 | Root | `AMR_Power_Safety_A.kicad_sch` | All seven child sheets exist; earlier power/safety interfaces are partially connected and Current Monitoring pins are imported but still require root wiring | Complete Sheet 06 interfaces, then connect Current Monitoring, regulators and connector boundaries |
| 2 | Pack Entry | `01_pack_entry.kicad_sch` | Functionally redrawn and verified: visible battery, fuse, contactor, shunt, precharge, control-power, relay-driver, decoupling and bus-sense circuits; seven root interfaces retained | Perform cosmetic field cleanup as needed; freeze exact parts and footprints only after current/inrush evidence |
| 3 | Branch Fuses | `02_branch_fuses.kicad_sch` | Structurally complete with F3/F4/F6/F7/F8/F9 and seven root interfaces; F8 is DNP | Freeze fuse holders and final ratings after load/wire evidence |
| 4 | Drive Safety | `03_drive_safety.kicad_sch` | Functionally redrawn and verified: visible K3 power path, e-stop coil path, K4 no-voltage-release hold, active-high inhibit, enabled LED and bus-sense divider; seven root pins are present | Connect remaining enable/e-stop/inhibit/output/sense interfaces through Sheet 07 and PCB-B boundaries |
| 5 | Arm Safety | `04_arm_safety.kicad_sch` | Functionally drawn and verified: K5 switched 7.5 V path, RSH2 Kelvin shunt, F5 output fuse, e-stop coil path, K6 no-voltage-release hold, active-high inhibit, enabled LED and discharge path; root pins are present | Connect remaining control/monitoring interfaces; later replace the conceptual K5/K6/L3 split with the selected relay's real multi-unit symbol and footprint |
| 6 | Current Monitoring | `05_current_monitoring.kicad_sch` | Functionally wired and netlist-verified: two INA226 channels, Kelvin filters, protected VBUS sensing, 3.3 V supply/decoupling, address straps, shared I2C pull-ups, separate alerts; its 12 root pins are present but unconnected | Connect shared power, Kelvin/VBUS, I2C and separate alert nets in the root and Sheet 07 |
| 7 | Regulators Logic | `06_regulators_logic.kicad_sch` | In progress: LM2596 input/return components are placed and wired; output switch/inductor/feedback node, AP2112K, XL4016 carrier, Orin boundary and new rail-sense blocks remain incomplete | Finish the LM2596 5 V block, then build 3.3 V, 7.5 V/Orin boundaries and rail-health sensing |
| 8 | Connectors | `07_connectors.kicad_sch` | J2-J11 placed with planned generic symbols; no wires/labels yet | Mark J7/J11 DNP, then wire J2/J3 and their three hierarchical interfaces before completing parent connections |

The root sheet rectangles do not need to be physically large. Their size only
needs to support readable sheet pins and wiring; child-page drawing area and PCB
layout are independent.

## Historical Next Work: Sheet 06 and Its Telemetry Boundary (superseded)

Do not repeat these completed/deferred tasks. The current manual sequence is
in PCB_A_REV_A_SIMPLIFICATION_PLAN.md; pre-relay arm sensing remains deferred.

1. Finish the LM2596 block: `U3.2 OUT`, the left side of `L4`, and the cathode
   of `D10` form `LM2596_SW`; the right side of `L4`, `U3.4 FB`, `C14+` and
   `C15` form hierarchical output `LOGIC_5V`. Returns go to `PACK_NEG` and no
   wire may bypass `L4`.
2. Complete the AP2112K monitor rail with its required input/output capacitors:
   `LOGIC_5V` feeds `VIN` and `EN`, `PACK_NEG` feeds `GND`, and `VOUT` becomes
   hierarchical output `LOGIC_3V3`.
3. Wire the XL4016 carrier boundary from `ARM_CONV_FUSED_POS` and `PACK_NEG` to
   `ARM_7V5_UNSW_POS`; keep its custom mechanical footprint provisional until
   the installed module is measured.
4. Define the Orin daughtercard boundary from `ORIN_CONV_FUSED_POS` and
   `PACK_NEG` to the selected compute output. Reserve enable, power-good and
   output-voltage sensing without assigning unsupported converter pins.
5. Add source-side divider/filter/test-point blocks for
   `ARM_7V5_UNSW_SENSE_DIV`, `LOGIC_5V_SENSE_DIV`, and
   `MON_3V3_SENSE_DIV`. Reserve `ORIN_PWR_SENSE_DIV` or `ORIN_PGOOD` until the
   converter is selected. Final ADC protection and pin assignment remain on
   PCB-B.
6. Add all Sheet 06 hierarchical labels, update its root-sheet pins and connect
   the power domains. Then connect the existing Sheet 05 I2C/alert/power nets.
7. Run ERC only after saving in KiCad. Do not externally edit `.kicad_sch` files
   while the KiCad lock file exists.

## Historical Telemetry and Operator-Panel Change Plan (superseded where noted)

### PCB-A changes

- Retain both INA226 channels on Sheet 05: pack at address `0x40` and arm at
  `0x41`, with independent alerts.
- Retain `SYS_BUS_SENSE_DIV` on Sheet 01 and `DRIVE_BUS_SENSE_DIV` on Sheet 03.
- Add pre-relay 7.5 V, 5 V and 3.3 V divider/filter/test-point blocks on Sheet
  06. These are voltage-health channels only; no additional low-power current
  monitors are required in Revision A.
- On Sheet 07, create a keyed `PCB_B_POWER_CONTROL` interface with dedicated
  protected logic-power/load-return contacts, carrying I2C, both INA226
  alerts, conditioned rail-sense outputs, e-stop/enable/relay feedback, inhibit
  controls, protected logic power as required, and multiple grounds.
- On Sheet 07, create a keyed `PANEL_UI` interface carrying protected panel 5 V,
  return, direct hardware status LEDs, main/e-stop/drive/arm controls, optional
  DNP legacy voltmeter feeds and the selected differential display-data pair.
- Keep the e-stop coil chains and manual enable latches entirely functional when
  the STM, graphical display or panel data link is absent.

### PCB-B and firmware dependencies

- Keep left/right ACS758 motor currents on `PB0 / ADC1_IN8` and
  `PC1 / ADC1_IN11` unless firmware and pin-map contracts are deliberately
  revised together.
- Reconcile the remaining slow rail-health inputs against encoder, proximity,
  I2C, UART, debug and Nucleo-header usage before assigning ADC pins. Use a
  reviewed external ADC if the native pin budget or analog routing is poor.
- Add ADC-side series resistance, clamps and reference-aware scaling on PCB-B.
  A 3.3 V rail must not be considered independently measured when the ADC uses
  that same failing rail as its reference; use `VREFINT` and/or a supervisor in
  that case.
- STM firmware will combine pack/arm INA226 data, slow voltage-health inputs,
  motor currents and conditioned safety/status states, then send a non-blocking
  5-10 Hz display packet. Fast safety and motor protection remain local and do
  not wait for display traffic.
- The panel physical layer is `TBD-SELECT`. Prefer RS-485 or CAN for a harness
  near power wiring; do not plan long-cable SPI or I2C.

## Pending Root Integration: Sheet 04 Arm Safety

1. Import the eight Arm Safety hierarchical pins into the root sheet.
2. Connect `PACK_NEG` to the common return network.
3. Route `ARM_7V5_UNSW_POS` from the future XL4016E1 output in Regulators Logic,
   not directly from the `ARM_CONV_FUSED_POS` converter-input branch.
4. Leave the enable, e-stop, inhibit, switched-output and Kelvin interfaces open
   only where their destination sheets have not yet been built.
5. Before footprint assignment, replace the conceptual K5 main-contact, L3 coil
   and K6 auxiliary-contact placeholders with a symbol and footprint whose pins
   exactly match the selected physical relay/contactor. The earlier Panasonic
   CB1a 1-Form-A candidate has no independent auxiliary hold contact and cannot
   realize K6 by itself.

## Deferred PCB-B Requirement: Individual Drive-Motor Current

- PCB-B shall include two provisional `ACS758LCB-050B` current-sensor channels:
  one for the left motor and one for the right motor.
- Each bidirectional sensor must be placed in series with one output lead of its
  respective MDD20A motor channel; sensing only the shared MDD20A supply cannot
  distinguish the two motor currents.
- Place both sensors at the PCB-B drive-power edge, directly between the MDD20A
  output terminals and the left/right motor connectors. Keep this high-current
  zone physically separated from the Nucleo, encoder and other quiet I/O zones.
- PCB-B shall include the sensor 5 V supply/decoupling, the documented
  10 kOhm/20 kOhm divider and 1 kOhm/100 nF filtering, and connections to STM32
  `PB0 / ADC1_IN8` for left current and `PC1 / ADC1_IN11` for right current.
- Final ACS758 range, package versus module implementation, high-current copper
  path, connectors, polarity and thermal performance remain to be frozen from
  measured motor current and the PCB-B/MDD20A mechanical arrangement.

## Sheet 01 Pack Entry Design Record

Build and review this sheet in small functional blocks:

1. Battery XT60 entry and protected return connection.
2. Battery-proximal F0 main-fuse mechanical/electrical boundary.
3. F0A always-available low-current control fuse.
4. Low-current maintained main-switch panel interface.
5. Master relay/e-switch coil driver and contact path.
6. Optional precharge and bus-ready sensing placeholders.
7. Reverse-polarity protection strategy and input TVS selection placeholders.
8. Pack shunt high-current boundary and Kelvin-sense connections.
9. Pack-voltage display output and protected voltage-presence feedback.
10. Hierarchical labels/sheet pins to the root schematic.

Do not freeze relay, TVS, fuse holder, shunt, connector footprint, or ordinary
PCB copper for the main trunk until the exact mechanical parts and current path
are confirmed. The main 30 A-class path is intended to use studs/busbar or an
independently validated heavy-copper implementation.

### Pack Entry Symbol Manifest

Place these symbols before the next review. Keep all unselected footprints
blank and do not wire the newly placed symbols until their references,
orientation, and completeness have been reviewed.

| Ref. | KiCad symbol | Value / role | Status |
| --- | --- | --- | --- |
| J1 | `Connector_Generic:Conn_01x02` | `BATTERY_IN_XT60` | Placed; exact XT60 footprint TBD |
| F1 | `Device:Fuse` | `30 A MIDI - PROVISIONAL` | Placed and wired |
| F2 | `Device:Fuse` | `1 A MAIN CONTROL - PROVISIONAL` | Placed and wired |
| K1 | `Switch:SW_SPST` | `MASTER_POWER_CONTACT_NO - TBD` | Placed and wired; generic contact placeholder |
| RSH1 | `Device:R_Shunt` | `0.75 mOhm, 100 A/75 mV - PROVISIONAL` | Placed; wiring pending |
| L1 | `Device:L` | `K1 MASTER RELAY COIL PLACEHOLDER - TBD` | Place; exclude from BOM and board because it represents the coil inside K1 |
| Q1 | `Transistor_FET:Q_NMOS_GSD` | `NVRGS055N06CLT1G - PROVISIONAL CANDIDATE` | Place; freeze only after K1 coil current and sourcing are confirmed |
| D1 | `Device:D` | `K1 COIL FLYBACK - TBD` | Place; exact diode and release behavior TBD |
| R1 | `Device:R` | `100R MASTER_GATE - PROVISIONAL` | Place |
| R2 | `Device:R` | `100k MASTER_GATE_PULLDOWN - PROVISIONAL` | Place |
| D2 | `Device:D_TVS` | `18 V BUS TVS - PROVISIONAL` | Place; exact power/package TBD |
| D3 | `Device:D_Zener` | `12 V MASTER_GATE_CLAMP - PROVISIONAL` | Place; provides margin below the candidate MOSFET's +/-20 V VGS limit |
| C1 | `Device:C` | `100n SYS_BUS_SENSE_FILTER - PROVISIONAL` | Place |
| R3 | `Device:R` | `47k 1% SYS_BUS_SENSE_TOP - PROVISIONAL` | Place |
| R4 | `Device:R` | `10k 1% SYS_BUS_SENSE_BOTTOM - PROVISIONAL` | Place; divider gives about 2.56 V at 14.6 V bus |
| C2 | `Device:C` | `100n 50V MAIN_CTRL_DECOUPLING - PROVISIONAL` | Place |
| C3 | `Device:C_Polarized` | `10u 35V MAIN_CTRL_BULK - PROVISIONAL` | Place |
| K2 | `Switch:SW_SPST` | `PRECHARGE_CONTACT_NO - DNP/TBD` | Optional placeholder; no footprint |
| RPRE1 | `Device:R` | `PRECHARGE_RESISTOR - DNP/TBD` | Optional placeholder; exact ohms/power depends on measured capacitance/inrush |

Do not place a generic reverse-polarity MOSFET yet. The keyed XT60 is the
current mechanical prevention and the active high-current reverse-polarity
strategy remains a reviewed design decision. Do not borrow a small-signal relay
pinout or assign a convenience footprint to K1/K2.

### Pack Entry Net and Adjacency Map

| Ref. | Terminal/net labels | Place beside | PCB adjacency importance |
| --- | --- | --- | --- |
| J1 | Pin 1 `PACK_RAW_POS`; pin 2 `PACK_NEG` | F1 at the protected board edge | Critical: shortest possible unfused positive path and strain relief |
| F1 | Input `PACK_RAW_POS`; output `PACK_FUSED_POS` | J1, D2 and K1 | Critical: battery-proximal fuse and busbar path |
| F2 | Input `PACK_FUSED_POS`; output `MAIN_CTRL_FUSED_POS` | F1 and the K1 driver block | Important: control tap must be upstream of K1 |
| K1 | Contact input `PACK_FUSED_POS`; contact output `MASTER_CONTACT_OUT_POS` | F1, RSH1 and optional K2/RPRE1 | Critical: high-current path and precharge bypass loop |
| RSH1 | Left/upstream load terminal `MASTER_CONTACT_OUT_POS`; right/downstream load terminal `SYS_BUS_POS`; upstream Kelvin `PACK_SHUNT_KELVIN_P`; downstream Kelvin `PACK_SHUNT_KELVIN_N` | K1 and the high-current busbar/studs | Critical for load path; Kelvin traces leave independently toward quiet monitor area |
| L1 | Coil positive `MAIN_CTRL_FUSED_POS`; coil low side `K1_COIL_LOW` | Q1 and D1 | Critical for a short coil/flyback loop; schematic-only coil placeholder |
| Q1 | Drain `K1_COIL_LOW`; gate `K1_GATE`; source `PACK_NEG` | L1, D1, R1, R2 and D3 | Critical: keep driver loop and gate protection compact |
| D1 | Cathode `MAIN_CTRL_FUSED_POS`; anode `K1_COIL_LOW` | Directly across L1 | Critical: shortest flyback path |
| R1 | Input `MAIN_SW_CMD_POS`; output `K1_GATE` | Q1 gate | Important: place close to Q1 gate |
| R2 | Top `K1_GATE`; bottom `PACK_NEG` | Q1 gate/source | Critical for a defined default-off state |
| D2 | Cathode `PACK_FUSED_POS`; anode `PACK_NEG` | F1/K1 protected-bus entry | Critical: short, wide transient-current loop; final TVS rating TBD |
| D3 | Cathode `K1_GATE`; anode `PACK_NEG` | Q1 gate/source | Critical for MOSFET gate protection |
| R3 | Top `SYS_BUS_POS`; bottom `SYS_BUS_SENSE_DIV` | R4 and C1 | Keep together in the quiet sense area, away from coil/switching nodes |
| R4 | Top `SYS_BUS_SENSE_DIV`; bottom `PACK_NEG` | R3 and C1 | Keep together; divider midpoint goes to PCB-B/STM conditioning |
| C1 | `SYS_BUS_SENSE_DIV` to `PACK_NEG` | R3/R4 midpoint | Important for noise filtering; keep sense return quiet |
| C2 | `MAIN_CTRL_FUSED_POS` to `PACK_NEG` | L1/Q1 control block | Critical: place closest to driver supply loop |
| C3 | Positive `MAIN_CTRL_FUSED_POS`; negative `PACK_NEG` | C2 and L1/Q1 | Important local bulk support; observe polarity |
| K2 | Contact input `PACK_FUSED_POS`; contact output `PRECHARGE_R_IN` | K1 and RPRE1 | Optional DNP/TBD branch across K1; keep loop compact if populated |
| RPRE1 | Input `PRECHARGE_R_IN`; output `MASTER_CONTACT_OUT_POS` | K2 and K1 | Optional; allow heat clearance and size only after inrush measurement |

Root-facing interfaces from this sheet are `SYS_BUS_POS`, `PACK_NEG`,
`MAIN_CTRL_FUSED_POS`, `MAIN_SW_CMD_POS`, `PACK_SHUNT_KELVIN_P`,
`PACK_SHUNT_KELVIN_N`, and `SYS_BUS_SENSE_DIV`. Other labels in this table are
local Pack Entry nets.

### Q1 Selection Envelope

Q1 is a low-side relay-coil driver, not a high-current robot-bus switch. Freeze
it only after K1 is selected and its minimum coil resistance, maximum continuous
coil voltage, and hot/cold coil current are known.

- N-channel enhancement MOSFET, low-side topology.
- `VDS` target at least 60 V for margin on the 14.6 V maximum pack bus.
- `VGS` absolute maximum at least +/-20 V, with D3 provisionally clamping gate
  to source at 12 V.
- Continuous drain-current rating at least three times the maximum cold-coil
  current at 14.6 V.
- `RDS(on)` specified at the available gate drive, not inferred from threshold
  voltage; target below 0.2 ohm at 4.5 V or lower.
- SOT-23 is acceptable when `Icoil^2 * RDS(on)` and temperature derating remain
  comfortably inside the package limit.
- Pinout must match `Q_NMOS_GSD`: pin 1 gate, pin 2 source, pin 3 drain.

Provisional candidate: onsemi `NVRGS055N06CLT1G`, 60 V, +/-20 V gate rating,
5.11 A headline drain rating, maximum 70 milliohm `RDS(on)` at 4.5 V, SOT-23,
AEC-Q101. Recheck availability and calculate against the selected K1 coil before
assigning its footprint or changing validation status from provisional.

## Sheet Ownership and Root Integration

Use one schematic symbol for each physical component. High-current shunts live
on their power-path sheets; the Current Monitoring sheet receives only their
Kelvin nets and does not duplicate the shunt symbols. External connectors live
on the Connectors sheet except J1, which is part of the battery-entry boundary.
The root sheet contains hierarchical sheet blocks and interface wiring, not a
second copy of the functional circuitry.

| Sheet | Primary component ownership | Main root interfaces |
| --- | --- | --- |
| Pack Entry | J1, F1, F2, K1 master contact/driver placeholders, RSH1 pack shunt, bus TVS, optional precharge, bus-sense divider | Inputs: panel main-switch command. Outputs: `SYS_BUS_POS`, `PACK_NEG`, pack Kelvin pair, bus-sense signal, pack-display supply |
| Branch Fuses | F3 drive, F4 arm-converter input, F6 Orin input, F7 logic input, optional F8 USB, F9 safety/monitoring | Input: `SYS_BUS_POS`. Outputs: separately fused branch-positive nets |
| Drive Safety | Drive relay/contactor, coil driver/suppression, hardware drive-enable latch, e-stop permission, feedback and indication | Inputs: drive fused power, safety/control power, e-stop and enable/inhibit. Output: switched drive power and enabled feedback |
| Arm Safety | Arm relay/load switch, driver/suppression, arm-enable latch, RSH2 arm shunt, F5 arm-output fuse, discharge path and indication | Inputs: un-switched regulated 7.5 V, safety/control power, e-stop and enable/inhibit. Outputs: switched/fused arm power, arm Kelvin pair and enabled feedback |
| Current Monitoring | Two INA226 ICs, input filters, address straps, decoupling, I2C pull-ups/links, alerts and test points | Inputs: pack and arm Kelvin pairs, pack/arm bus voltage, 3.3 V. Interface: I2C and alerts to PCB-B/STM |
| Regulators Logic | Integrated LM2596S 5 V stage and support parts, XL4016E1 carrier boundary, Orin converter/daughtercard boundary, 3.3 V monitor rail, rail-status conditioning and LEDs | Inputs: fused arm, Orin, logic and optional USB branches. Outputs: un-switched 7.5 V arm rail, Orin supply, 5 V logic, 3.3 V monitoring |
| Connectors | Drive, arm, Orin, logic, panel display, e-stop/enable panel and PCB-B control connectors; keyed pinouts and ground/star interfaces | Receives all external-facing power, control, indication and communication nets from the other sheets |

Root power flow:

`J1 -> F1 -> K1 -> RSH1 -> SYS_BUS_POS -> Branch Fuses`

Branch flow:

- Drive: branch fuse -> Drive Safety -> MDD20A connector.
- Arm: branch fuse -> XL4016E1/regulator -> Arm Safety -> RSH2/F5 -> SO-101 connector.
- Orin: branch fuse -> selected converter/daughtercard -> Orin connector.
- Logic: branch fuse -> LM2596S 5 V -> 3.3 V monitoring/PCB-B connectors.
- Safety/monitoring: branch fuse -> relay drivers, indicators and monitoring.

The off-board e-stop enters through the Connectors sheet and hardwires into the
Drive Safety and Arm Safety permission chains. It does not open K1, so compute,
STM logic and diagnostics remain powered during an e-stop. The off-board main
switch enters through the Connectors sheet and commands the Pack Entry K1
driver; K1 is the whole-robot battery disconnect after orderly compute shutdown.

### Actual KiCad Fuse Reference Schedule

The earlier requirements used functional shorthand `F0` for the main fuse and
`F0A` for its control tap. The actual KiCad project uses conventional sequential
references so automatic annotation and BOM handling remain straightforward:

| KiCad ref. | Function | Provisional value |
| --- | --- | ---: |
| F1 | Main battery fuse | 30 A MIDI |
| F2 | Main-switch/master-control feed | 1 A |
| F3 | Drive/MDD20A branch | 15 A ATO/ATC |
| F4 | XL4016E1 arm-converter input | 7.5 A ATO/ATC |
| F5 | Post-relay 7.5 V arm output | 7.5 A ATO/ATC |
| F6 | Orin converter input | 15 A ATO/ATC, pending converter selection |
| F7 | LM2596S logic-converter input | 3 A ATO/ATC |
| F8 | Powered-USB converter input | 5 A ATO/ATC, optional/reserved |
| F9 | Safety coils, displays, and monitoring | 2 A ATO/ATC |

## Open Decisions and Evidence Needed

- Exact battery/BMS continuous and peak-current ratings from label/vendor.
- PCB envelope, mounting-hole coordinates, enclosure clearance, and airflow.
- Exact board-mounted XT60 implementation and strain relief.
- Exact MIDI fuse holder and ATO/ATC PCB fuse holders.
- Master, drive, and arm relay/e-switch part numbers, coil voltages, contact
  ratings, auxiliary feedback, suppression, and footprints.
- XL4016E1 and existing LM2596S module dimensions and thermal arrangement.
- Exact Orin carrier input requirements and converter selection.
- Main, e-stop, enable, display, and indicator panel part numbers.
- Measured drive, arm, Orin, and peripheral current/inrush profiles.

## Update Convention

At the end of each PCB design session:

1. Mark the affected sheet status in the table.
2. Record any new exact part number, calculation, net name, or interface.
3. Keep provisional choices explicitly marked `PROVISIONAL` or `TBD`.
4. Record ERC/DRC results separately from bench and robot validation.
5. Set one unambiguous next action for the next conversation.

## Session History

- 2026-08-25: Established PCB-A requirements and KiCad implementation plan.
- 2026-08-25: Created the root schematic and all seven child sheets. Verified
  filenames/pages in the saved root schematic. Next action is to construct
  `01_pack_entry.kicad_sch`, beginning with the battery connector and protected
  entry architecture.
- 2026-08-26: Verified J1 in the saved pack-entry sheet as a generic two-pin
  connector with reference `J1`, value `BATTERY_IN_XT60`, and no assigned
  footprint. Two short wires are present, but the requested `PACK_RAW_POS` and
  `PACK_NEG` net labels are not yet in the saved schematic. Next action is to
  attach those local labels before adding F0.
- 2026-08-26: Verified local labels `PACK_RAW_POS` and `PACK_NEG` are saved and
  electrically anchored to the J1 pin-1 and pin-2 wire endpoints. Next action
  is to place the provisional 30 A main-fuse symbol with no footprint.
- 2026-08-26: Verified the main-fuse symbol as `F1`, value
  `30 A MIDI - PROVISIONAL`, with no footprint. Adopted sequential KiCad fuse
  references F1-F9 in the build log; older F0/F0A names remain functional
  shorthand until supporting requirements are normalized.
- 2026-08-26: Verified F1 is electrically horizontal with its input wire and
  label `PACK_RAW_POS` on the left and output wire and label
  `PACK_FUSED_POS` on the right. Next action is F2, the separately protected
  main-control feed tapped before the master power contact.
- 2026-08-26: Verified F2 is electrically horizontal from `PACK_FUSED_POS` to
  `MAIN_CTRL_FUSED_POS`, with value `1 A MAIN CONTROL - PROVISIONAL` and no
  footprint. Next action is a generic normally-open K1 master-contact
  placeholder; exact relay/e-switch pinout, coil, rating, and footprint remain
  TBD rather than being inferred from a low-current library relay.
- 2026-08-26: Verified the normally-open master-contact placeholder is wired
  correctly from `PACK_FUSED_POS` to `MASTER_CONTACT_OUT_POS`, with value
  `MASTER_POWER_CONTACT_NO - TBD` and no footprint. Its saved reference is
  `SW1`; change this to `K1` before proceeding so it is not confused with the
  off-board operator main-control switch.
- 2026-08-26: Verified the master-contact placeholder reference is now `K1`.
  The next component is `Device:R_Shunt`, using separate load and Kelvin pins
  for the provisional 100 A/75 mV total-pack shunt.
- 2026-08-26: Verified `RSH1` uses `Device:R_Shunt`, value
  `0.75 mOhm, 100 A/75 mV - PROVISIONAL`, with no footprint. Its load-current
  pins are horizontal and its separate Kelvin pins are available for the pack
  INA226 measurement path.
- 2026-08-26: Completed and reviewed the Pack Entry and Branch Fuses sheets.
  Pack Entry exposes seven root interfaces; Branch Fuses contains F3/F4/F6/F7/F8/F9,
  with F8 DNP and provisional ratings retained pending current, wire and thermal evidence.
- 2026-08-26: Directly populated the Drive Safety sheet with the 16-component
  placement-only manifest. `L2` and `K4` are excluded from BOM and board because
  they represent parts of the TBD K3 relay. KiCad CLI BOM, netlist, ERC and PDF
  export all completed successfully. ERC reports 50 expected unconnected-pin
  violations because no Drive Safety wiring or hierarchical labels exist yet.
- 2026-08-26: Completed direct-file wiring and labeling of the Drive Safety
  sheet. Components and wire endpoints were snapped to the 50 mil grid. The
  exported netlist confirms the K3 contact path, e-stop coil path, K4 self-hold,
  active-high Q3 inhibit, enabled LED and bus-sense divider exactly as intended.
  Seven hierarchical interfaces are present: `DRIVE_FUSED_POS`,
  `DRIVE_ESTOP_OK_POS`, `DRIVE_ENABLE_REQ_POS`, `DRIVE_INHIBIT_HI`, `PACK_NEG`,
  `DRIVE_SW_POS`, and `DRIVE_BUS_SENSE_DIV`. KiCad CLI netlist, BOM, PDF and ERC
  exports pass. Standalone child-sheet ERC reports only eight hierarchy-context
  messages (six missing-parent sheet-pin messages and two dangling child labels);
  there are no unconnected component pins or wire endpoints. Next action is to
  import and connect these seven pins in the root schematic.
- 2026-08-26: Functionally redrew Pack Entry in the KiCad editor. The main
  `J1 -> F1 -> K1 -> RSH1 -> SYS_BUS_POS` current path, parallel DNP precharge
  path, F2 control branch, D2 TVS, K1 coil/MOSFET driver, C2/C3 decoupling and
  R3/R4/C1 bus-sense divider are now shown with direct intra-circuit wiring.
  Local labels were reduced from 34 to 17 while all original net memberships
  and seven hierarchical interfaces were retained. KiCad CLI netlist, BOM, PDF
  and ERC exports pass; the ten standalone ERC messages are only missing-parent
  hierarchy context (seven sheet-pin and three dangling-label messages). Next
  action is to redraw Branch Fuses as a visible distribution circuit.
- 2026-08-26: Functionally redrew Drive Safety in the KiCad editor. The K3
  switched-power path, L2/D4/Q2 coil driver, K4/R5/R6/D5 no-voltage-release
  enable circuit, Q3/R11/R7 active-high inhibit, R10/D6 enabled indicator and
  R8/R9/C4 bus-sense divider are now directly wired as visible blocks. Local
  labels were reduced from 28 to 7 while all original net memberships and seven
  hierarchical interfaces were retained. KiCad CLI netlist, BOM, PDF and ERC
  exports pass; the nine standalone ERC messages are only missing-parent
  hierarchy context (seven sheet-pin and two dangling-label messages). Next
  action remains the functional redraw of Branch Fuses before root integration.
- 2026-08-26: Updated the root schematic after the functional sheet redraws.
  KiCad netlist export confirms F3.2 and K3.1 now share `DRIVE_FUSED_POS`, while
  Pack Entry and Drive Safety returns share the Pack Entry `PACK_NEG` net. The
  existing `SYS_BUS_POS` connection from Pack Entry through Branch Fuses remains
  intact. Other Drive Safety control, output and sense pins remain intentionally
  open until Connectors, monitoring and control interfaces are defined. Next
  action is to build Sheet 04 Arm Safety.
- 2026-08-26: Completed and re-reviewed the Arm Safety functional schematic.
  The visible K5/RSH2/F5 power path, Kelvin taps, e-stop coil suppression,
  no-voltage-release enable hold, active-high Q5 inhibit, discharge resistor and
  enabled LED all export with the intended net memberships. K6 and L3 are
  excluded from the BOM and board because they are conceptual representations
  of the future K5 auxiliary contact and coil. KiCad CLI BOM, netlist, PDF and
  ERC exports complete; the twelve standalone ERC messages are only child-sheet
  hierarchy context (eight non-existent-parent messages and four labels whose
  nets have only one local component pin). Before footprint assignment, K5/K6/L3
  must be replaced by the exact selected relay's pin-complete symbol/footprint;
  the provisional Panasonic CB1a 1-Form-A candidate cannot provide K6. Next
  action is to import and connect the eight Arm Safety pins in the root.
- 2026-08-27: Confirmed that individual left/right drive-motor current sensing is
  deferred to PCB-B rather than duplicated on PCB-A Current Monitoring. PCB-B
  shall include two provisional ACS758LCB-050B channels, their analog
  conditioning and STM ADC interfaces. Sheet 05 Current Monitoring remains the
  two-channel INA226 implementation for total pack and total arm measurements.
  Next action is to place U1 and U2 without wiring.
- 2026-08-27: Placed and reviewed U1 `INA226 PACK MONITOR - 0x40
  PROVISIONAL` and U2 `INA226 ARM MONITOR - 0x41 PROVISIONAL` on Sheet 05.
  Both retain the library's provisional VSSOP-10 footprint and have sufficient
  surrounding space for filters, address straps, I2C and alert circuits. The 20
  standalone ERC errors are the expected ten unwired pins per device. Next
  action is to place the matched Kelvin input-filter components.
- 2026-08-27: Retained the two individual ACS758 motor-current channels on
  PCB-B. Their required location is a dedicated drive-power edge zone directly
  between the MDD20A outputs and the motor connectors, not near the Nucleo or
  encoder/quiet-I/O area. PCB-A therefore retains only total-pack and total-arm
  current monitoring.
- 2026-08-27: Sheet 05 placement progressed through the two INA226 devices,
  matched Kelvin filters, current-limited VBUS filters, local and bulk 3.3 V
  decoupling, and four three-pad address selectors. JP1/JP2 default U1 to 0x40;
  JP3/JP4 default U2 to 0x41. Solder jumpers are intentionally excluded from
  the BOM but remain on-board; their exact footprints are deferred. Next action
  is to add the single shared I2C pull-up pair.
- 2026-08-27: Completed Sheet 05 component placement. The BOM export contains
  25 physical components: U1/U2, C5-C11, R18-R27 and TP1-TP6. JP1-JP4 are
  intentionally omitted from the BOM but retained on-board as configurable
  solder-jumper features. Standalone ERC reports 72 expected unconnected-pin
  errors because functional wiring has not started. Next action is the visible
  U1 pack Kelvin input circuit.
- 2026-08-27: Functionally wired both INA226 Kelvin input paths. TP3/R18 feeds
  U1 Vin+, TP4/R19 feeds U1 Vin-, and C5 bridges the filtered U1-side nodes;
  TP5/R20, TP6/R21 and C6 repeat the same structure for U2. Visual review and
  standalone ERC confirm no remaining unconnected pins in either Kelvin block.
  Next action is the two protected VBUS input circuits.
- 2026-08-27: Completed and netlist-verified all Sheet 05 functional blocks.
  U1 and U2 have protected VBUS inputs, matched Kelvin filters, 3.3 V
  decoupling, address defaults 0x40/0x41, shared I2C pull-ups, and independent
  active-low alert outputs with pull-ups and test points. The sheet exposes 12
  interfaces: `SYS_BUS_POS`, `ARM_PWR_OUT_POS`, `PACK_NEG`, `LOGIC_3V3`, four
  Kelvin inputs, `I2C_SDA`, `I2C_SCL`, `PACK_MON_ALERT_N`, and
  `ARM_MON_ALERT_N`. Standalone ERC still reports parent-context and power-drive
  messages; root integration is the next action.
- 2026-09-24: Approved and documented the hybrid operator-panel and expanded
  rail-health architecture. PCB-A retains direct safety/status LEDs and both
  INA226 channels, adds pre-relay 7.5 V, 5 V and 3.3 V voltage-health outputs,
  retains existing system/drive-bus sense, and reserves Orin sense/power-good.
  PCB-B/STM aggregates this data with left/right motor current and drives the
  informational display over a robust serial link. Updated the Sheet 06/07/root
  implementation sequence; no `.kicad_sch` file was changed in this update.
# 2026-11-01 connector standardization and arm fuse order

Latest user-saved placements backed up and verified (62 files); native editors
fully closed before source edits. Konnect saved J3/J4 MPN+footprint to
Wurth691137710002, matching J6; J2 already uses691218410002. Pin polarity,
all references and connector nets retained. Connector note/hidden fields updated.
Arm path now converter -> F5 -> K5 -> RSH2 -> output, matching the drive's
fuse-before-relay ordering. Four intentional pin-net changes;613 others retained.
Control/emergency/Kelvin/output consumers retained. New fused segment assigned
existing arm-power class without changing sizes. Root ERC0/0; changed arm and
connector renders reviewed; independent connector source/library review PASS.
PCB sync dry-run refused two footprint IDs and four conservative zone-related
pin-net changes, non-mutating. Current-task native F8 exception requested;
PCB transfer and saved preservation/DRC comparison remain pending.
[Current status/evidence](_connector_arm_standardization_20261101/status.md).
No placement/routing/thermal/manufacturing completion claimed.

# 2026-11-02 MOD3 capacitor simplification and populated 3D coverage

Completed in canonical schematic and PCB after a verified 62-file dependency
backup. C59/C60 retain two 22 uF/25 V GRM32ER71E226KE15L capacitors and 1210
footprints; C61/C62 removed. TI's 5 V/500 kHz reference supports the prototype
pair. The remaining input, bootstrap, feed-forward and soft-start capacitors
retain their separate functions. R95 value text moved clear of C63.
Root ERC zero errors/warnings; all retained source records and nets unchanged.

Nine drawing-derived provisional model assets attached through Konnect to nine
local footprint families / 18 board references. All 197 populated footprints
now have resolving model links; TP1-TP20/H1-H4 are intentionally bodyless.
MOD1 depicts two terminals; fuse seating height is assumed. Exact Wurth STEP
retrieval returned an HTML challenge and was rejected; no supplier CAD download
success or exact packaging-fit claim is made.

The model tool stripped KiCad unit/pin metadata on its trial, so the user-approved
native working-copy workflow repaired only the 18 unit maps. F8's Update
footprint fields option was OFF, preserving test-point position exclusions.
Full non-model native equality, poses, fields, 605 logical pad nets, model hashes
and project settings passed. Independent review accepted the post-refill copy.
Native Save a Copy promoted only the board; canonical SHA256 equals reviewed
candidate 15199ec1312b38078bfcd3aaf0b036889a048f5485b56691f9b61acdaa30ce55.
DRC now 456 unconnected, 148 geometry/library warnings, four known optional
parity placeholders. No new geometry findings; 15 stale-fill errors cleared.
Placement/routing and physical current/transient/thermal/fit qualification remain.
[Completed task and evidence](_mod3_caps_3d_20261102/status.md).

# 2026-11-04 cost selections implemented, including onboard F1

Completed in the main schematic, local symbol/footprint/model libraries and PCB:
R43–R49 cost families, Bourns SRP1265A-3R3M L5, TPS56836 MOD3,
Hongfa HFV16 K1 / HFKW K3/K5 and Littelfuse MAXI30A F1 with Keystone3555-2
PCB holder. Both F1 purchased items are recorded. U14 TPS259824 is retained
because the cheaper8A alternative loses current/thermal headroom. Relevant
sheet notes and MPN/manufacturer/footprint fields updated. New relay/fuse3D
envelopes are labelled provisional, not exact supplier fit models.

Dependency-complete81-file backup verified. Native F8 applied the guarded MCP's
refused footprint migrations on a copy; TPposition exclusions restored.
Independent review accepted final native Save a Copy promotion. Main PCB hash
c9702349341d475799caa207212b854ab4ea2c2e419ab731540603cb8366445b equals the
reviewed candidate;13promoted assets match; main project settings unchanged.
All221footprint poses/identities/paths retained,417original tracks and14vias
exact. Eight obsolete coil stubs replaced;11short coil tracks/two vias and
four output extensions reconnect new NO5 pins. No unrelated routing changed.

Canonical root ERC0errors/0warnings. Connectivity and native preservation PASS.
Saved/refilled DRC0non-connectivity errors,289missing connections,151design
warnings plus4existing optional parity placeholders; no new warning records.
Resume placement/routing and physical qualification, not manufacturing release.
[Completed task, BOM and evidence](_cost_implementation_20261104/status.md).

