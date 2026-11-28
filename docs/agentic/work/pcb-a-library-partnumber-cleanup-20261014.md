# PCB-A Library and Part-number Cleanup Plan

> **For agentic workers:** One native-design writer at a time. Use systematic debugging and test-first checks for tooling changes; independent review follows the final result. No recursive agents.

**Goal:** Reconcile PCB-A's selected component identifiers and library definitions without changing the approved circuit, pin mapping, copper/paste geometry or component placements.

**Architecture:** Diagnose the saved/native warning baseline, preserve a byte-verified backup and disposable copy, then apply exact-revision MCP cleanup batches. Manufacturer identifiers come from existing verified selections or explicitly reviewed package-compatible passive choices, never placeholder MPNs. Metadata equality is not physical qualification.

**Tech stack:** KiCad10.0.6, Konnect MCP, pinned locally qualified connector where required, native exported netlists/BOMs/ERC/DRC and generated JSON evidence.

**Spec:** Kartik's current request to complete library/part-number cleanup; preceding integration's next bounded task in konnect-custom-pad-transfer-20261014.md and PCB/PCB_A_KICAD_BUILD_LOG.md.

**Current outcome (2026-10-17):** Schematic and PCB metadata synchronization are
complete. Main saved/reopened physical checks and final independent acceptance
passed through the specifically approved native-GUI exception. Library refresh
is deferred, not silently included in metadata completion. The board remains
unrouted staging, not fabrication-ready.

## Scope, authority and ownership

- Canonical project PCB/AMR_Power_Safety_A/AMR_Power_Safety_A.
- Initial board SHA8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52; .proc738...7642; .prl9b1e...2c58. Verify current bytes before mutation.
- Preserve211footprints/638pads, placements, rotations, sides, pad nets, exact pin map, four custom USB lands/.05mm mask/12paste windows, safety/control behavior and all approved electrical values. New parts remain temporary staging; no routing or power-budget redesign.
- Coordinator owns native operations/evidence helpers/task/tracker/build log. Electrical specialist owns read-only part-number audit and package-compatible recommendations; reviewer is independent/read-only. Tooling source edits, if needed, get a separate bounded writer handoff before editing.
- Allowed native write set: metadata/proven geometry-equivalent library refresh on the canonical project and portable local libraries. Existing schematic custom fields remain; newly normalized/procurement identifiers should be hidden so drawing readability stays unchanged. No global library/table/config or installed connector replacement.
- Canonical authoring only through Konnect MCP; never text edit native KiCad files. Ordinary authored docs/helpers use apply_patch. No commits/publication, purchase/fab, robot runtime or energizing.
- Do not clear a warning by disabling its rule, arbitrary rebind, changing values or deleting useful source fields. Preserve DNP/reserved K2/RPRE1/J7/J11 rather than invent physical parts. Selection/fit/current/thermal/process/firmware holds remain explicit.

## Acceptance checks

- [x] Confirm baseline/hash/editor ownership; export authoritative current BOM/graph and preserve backup/copy.
- [x] Audit part-number keys versus actual selected MPNs, datasheet links, procurement specifications, generic passives and intentional unassigned/DNP entries; classify every unresolved item.
- [ ] Preview native library refresh by exact allowlist; distinguish metadata/artwork/model differences from physical pad/drill/paste changes. Only geometry-equivalent changes qualify as cleanup.
- [ ] Test one representative disposable refresh and metadata sync; compare identity, all pads/nets, artwork/readability and saved/reopened DRC before broader application.
- [ ] Apply verified cleanup to canonical; read back BOM/property/geometry/identity and save/reopen. Repeat native graph/ERC/DRC, classify remaining warnings honestly.
- [ ] Independent scoped review and tracker/build-log handoff. Complete metadata/library cleanup only if evidence meets scope; physical qualification or unavailable tool checks must not be claimed complete.

## Review focus

1. Alias normalization must retain manufacturer/package suffix, selected values and evidence provenance; procurement specifications are not MPNs.
2. Refresh must not change electrical/physical geometry, pin numbering, custom pad coordinate frames or paste/mask settings.
3. Hidden metadata additions must not introduce schematic text overlap; native drawing changes need rendered review.
4. Library/metadata warning suppression is forbidden; preserve unrelated custom fields and DNP intent.
5. Timeout/partial IPC outcomes need readback before retry; no stale revision or file fallback on an open board.

## Baseline / ledger

Fresh initial main-board hashes match preceding saved211-footprint integration; no editor is addressable initially. Previous exact DRC baseline823:474unrouted errors,146library mismatches,199symbol-field warnings and4unassigned footprints. ERC0. Reconfirm through native checks on the task copy; do not infer fabrication readiness.

Context validator reports existing stale snapshots; current role/task/source information is used instead of automatically replacing hashes. No context/skill/permission/personal-memory changes are authorized by this cleanup.

## Continuation checkpoint

- Verified 35 native files in backup-native and disposable copy. Canonical and restored copy board both remain SHA256 8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52; no main-board changes yet.
- Read-only audit covers all 215 references: 71 existing identifiers, 119 physical proposals, retained MOD1 supplier-assembly identity hold, 20 copper pads and four intentional reservations. Exact C3 lifecycle and Q12 order suffix need disposition; preserve resistor precision, J4 variant/polarity and all physical holds.
- Existing connector library dry-run refused 42 references: 40 unlocked-field clauses, MOD3 custom pad mask margin, U9 footprint mask margin. Remaining 169 previewed only. No bulk apply.
- C1-only actual-copy prototype removed one native library warning but regenerated its two pad UUIDs. Saved experiment retained as c1-representative.kicad_pcb; copy restored byte-for-byte from backup after normal editor closure. Do not promote the prototype.
- Bounded tooling writer owns pcb_sync.rs and pcb_footprint_update.rs in the isolated Konnect clone. Tests first exposed missing metadata sync, conflicting alias acceptance, unlocked/custom-margin refusal and lost pad UUIDs. Production edits are pending independent source and actual-copy qualification; installed connector remains unchanged.
- Current coordinator owns native edits only. Part-number auditor owns its JSON/Markdown report; independent reviewer remains read-only. No concurrent native writers.
- Task-owned blank startup/error editor was identified and scoped-stopped before valid copy preparation; no canonical mutation. Subsequent valid copy editor closed normally. Host process check now reports no PCB/schematic editors. A leftover task-copy project lock is not bypassed for schematic writing; native board launch will rebind the exact copy if needed.
- Fresh MCP component snapshots cover root plus nine child sheets; root has no component placements. Native field additions must preserve existing drawing and graph. Task remains incomplete pending reviewed metadata edits and library refresh.
- Representative C1 source metadata batch exposed a second installed-tool defect: after updating Datasheet and adding MPN, three requested fields failed with symbol-not-found, while transport reported isError:false. Component readback then refused an unclosed parenthesis. Artifact c1-metadata-refused.json and corrupt copy bytes retained; ONLY closed copy 01_pack_entry was restored and its SHA matched backup. Fresh component readback passed. Canonical never changed. Tooling writer scope extended narrowly to sch_components.rs for test-first repair using the actual backed-up fixture; no retries on the corrupt file.
- Ten before-render SVG pages exported and native copy-before ERC0/netlist captured. A subsequent SVG export after the failed partial write is not proof of valid source. Do not use it as a success claim.
- Electrical follow-on closed exact identifier proposals: C3 Panasonic EEUFR1H100 unsuffixed straight-lead 10uF50V/D5/P2, Q12 Nexperia current OPN PMV20XNER. Values and footprints unchanged, fit/thermal/receiver holds retained. Reviewed metadata plan now covers187 references with changed fields; excludes MOD1 identity/copper pads/reservations. Proposal identifiers do not mean physically qualified purchasing release.
- Coordinator helper cleanup_mcp.py executes actual task-local pinned Konnect MCP against fixed copy/canonical paths; source/copy/canonical hash and revision guards, all211 footprints/638pad snapshot and partial error checks. Test-first five-case guard suite: four expected RED failures, then5/5 GREEN and compile check passed. Independent source/metadata-plan review requested before native new-candidate probes.
- Independent helper review reproduced four material gaps: loose canonical-batch qualification, metadata plan/preimage provenance, source update permitting changed values/nets, and omitted paste graphics. Four additional regression cases reproduced RED then9/9 GREEN after bounded guards. Current helper binds literal metadata/input/qualification hashes and exact selected actions, compares every source property/placement outside requested fields, preserves timed-out attempted requests, preflights value/pad-net preservation and compares copper/mask/paste primitives while allowing library-owned artwork refresh. Independent re-review pending; native candidate not yet exercised.
- Re-review found omitted action/reference scope could match an empty proof and later expand. Regression reproduced RED; action must now be present and board mutation must use explicit reference scope. Suite11/11 GREEN, including sparse unconnected exported-map equivalence. Canonical qualification still unavailable/refused.
- LED source-audit correction: Lite-On direct PDF fetched only indexed text/blocked HTML, not geometry or cathode drawing. Secondary manufacturer-authored mirror text is readable but screenshot pixels/local download remain unavailable. D6/D9 stay candidate-only, no new MPN applied. Metadata plan corrected185 changed references;188 physical identities supported (71 existing+117 new), MOD1 assembly identity and LED drawing holds remain. Do not count supplier snippets as pin-map validation.
- Final bounded helper gate PASS at SHA cf4ac18a866aaaf415dc8c31eb45d22d8af1e279f30816b4807622557448a364. Read-only actual copy snapshot with prior immutable9e70 candidate completed:211footprints/638pads/allplaced-footprint graphics, baseline copy and main hashes unchanged. No metadata/library mutation yet; copy editor normal closure requested before repaired metadata test. New Rust candidate source gate/build still pending.

## 2026-10-15 resume

User requested continuation after workspace-credit interruption. Fresh host
inspection reports no PCB/schematic editors. All35canonical and disposable-copy
manifest entries still match the saved pre-cleanup hashes; main board remains
8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52.
Helper/plan/input hashes match the independently reviewed checkpoint;11guard
tests pass freshly. Context validator again reports the existing22changed source
snapshots; current role/task sources refreshed, no snapshot/permission changes.
The Rust workspace log reaches its final doc tests, but worker must confirm
complete counts/build status and pin the final feature-correct binary. Its
read-only source reviewer is resumed; no native cleanup applied or claimed yet.

2026-10-15 independent Rust source gate PASS: exact three handed-off source
hashes match; metadata/hidden-fields/alias conflicts/plan revision, compact-C1,
keep-upright, mask precedence, pad identity, custom geometry and native staged/
committed checks reviewed. Restored focused20/identity21/custom14 and full
workspace2325passed/0failed/45ignored(39summaries) observed; negative controls
18pass/2expected failures before restoration. No new material source finding.
Legacy ordinary-library missing-payload policy is still explicitly outside this
bounded extension. Candidate immutable binary completion and actual editor/
saved/reopened field/pad/paste/graph/ERC/DRC checks remain; source gate is not
native or fabrication qualification.

Fresh strict lint found three clone-on-Copy calls introduced by the cleanup
source changes. Worker is removing only those redundant clones, then rerunning
focused/workspace/fmt/diff/lint/build. Previous source gate is tied to its old
hashes until the reviewer accepts this narrow delta. No native mutation or
installed-tool replacement while the new candidate is unfinished.

Mechanical lint corrections independently confirmed by reversing only those
four edits in memory and recovering the exact prior reviewed file hashes.
Current source gate: pcb_sync3d29eb35cb26f5dd8d8059af5715b2dcba10279f406f84c94313a4c0a8e001c0;
pcb_footprint_update d7c8fa8610f1c5d8d5ec68029149a79a4679f65a2a1d255926c4c5a229e5f0db;
sch_components e1a396fea66069e2731fd7a6168a2de3fa4de2e7719be5d135dce4e133fb1833.
Fresh strict lint now fails ONLY on baseline Windows REPLACED_BINARY_CHILD
dead_code in router/meta_tools.rs862; it was not changed or suppressed. Fresh
fmt/diff checks pass. Focused/full tests and final binary still pending.

Fresh final focused20/identity21/custom14 and complete workspace rerun now
pass:2325passed/0failed/45ignored across39summaries (worker observed exit0;
coordinator independently summed final log). New application build/pin is the
remaining tooling prerequisite. Installed and earlier immutable candidates
remain untouched; no native cleanup or hardware result claimed.

Pinned candidate7f0048f8a2f499f1286336424926b67c71abc5b99f4d2e5712ab47f0ecc95dc9
now qualified at source and built without installation. Actual COPY C1 metadata
batch succeeds; independent component getter preserves its UUID/value/pose/
footprint and old procurement fields while returning all requested identifiers.
ERC0. Ten native SVG drawing bodies are identical to fresh baseline after ignoring
ONLY the exporter timestamp in the non-rendered SVG title. This proves hidden-
metadata drawing non-regression, not a new all-page legibility review. Main and
copy board bytes unchanged; only expected copy01sheet hash changed. Full metadata
and library refresh/save-reopen qualification still pending.

All185 reviewed COPY metadata edits now complete across9children. Fresh native
BOM has215rows,188equal MPN aliases and0alias conflicts; Values/Footprints
unchanged. Netlist comparison preserves215components/146nets/593pin memberships,
component identities/population flags and all exact net memberships. ERC0.
All10native SVG drawing bodies are identical after ignoring ONLY the non-rendered
export timestamp title. This is hidden-metadata non-regression, not a fresh whole-
design legibility approval. All35canonical files remain baseline; exactly9copy
childschematics changed. after-all-metadata-input-manifest.json SHA256
80e2f1d97edfea7a2e64cd4754ed275c175a3f508893a0691d66f0c5e1c83f28
binds the next COPY library/native-board stage. Evidence copy-all-metadata-final,
copy-after-metadata-bom/net/erc and schematic-after-metadata. Canonical cleanup
still pending actual library/source save-reopen qualification.

## 2026-10-16 bounded metadata release

User approved completing the independently safe metadata portion first after
the delay report. Library refresh is explicitly DEFERRED, not a prerequisite for
this schematic-only release: actual C1 trial on the pinned candidate changed two
padKIIDs and introduced1nm position drift. Pad-number/net names remained equal;
the UUID-sorted guard's first diagnostic mentioned nets but did not establish a
real net swap. The guard stopped before save. Saved copy and canonical boards
remain original8ea702..., no failed refresh is promoted. Source-to-PCB metadata
sync is also outside this release; board warnings are not claimed resolved.

Fresh native CLI reload of saved COPY hierarchy: copy-metadata-release.net
preserves215components/146nets/593pin memberships and all identity/value/
footprint/libsource/sheetpath/tstamps. Fresh BOM is identical to prior verified
copy BOM. ERC0. All10native SVG drawing bodies match baseline, ignoring only the
non-rendered export timestamp title. No GUI PCB save/reopen is claimed or needed
for unchanged board bytes. copy-qualification.json binds ONLY action metadata,
185references, exact binary/plan/original-input/current-copy-output hashes;
SHA256 dab2cef5aafe5cf34515e56e0e2629b807edf4de369b9840563566286c26d888.
Canonical35files and backup35files freshly match all original hashes. Helper
refusal tests11/11PASS. Independent metadata-only release review requested.

Host has no kicad/pcbnew/eeschema process. Three owner-matching stale lock files
were hash-preserved by moving exact paths to stale-locks-20261016; no active lock
was bypassed and no native design file changed. Canonical application and fresh
final exports/readback remain pending below.

Metadata-only independent release gate GO on exact copy-qualification SHA above.
Reviewer replayed all9getter/batch/getter triples and exact185reference plan;
all requested fields and all other source properties preserved. Independently
verified35baseline/35backup/35copy-stage hashes,215BOM rows/188equal MPN alias
pairs,215/146/593graph/identity/population preservation,ERC0 and10SVG equality.

Canonical metadata applied through the unchanged pinned MCP helper, not file
editing. Report canonical-metadata-final.json has failure:null, process_exit:0;
all9before/after component getter comparisons preserve every non-requested
field/placement. Helper printed changes:0 because metadata result has no PCB
changes array; actual185edits are proven by9batch requests and getters.

Fresh main exports: canonical-after-metadata.net component content INCLUDING
metadata equals the qualified copy exactly;215components/146nets/593memberships
and all baseline net sets unchanged. canonical-after-metadata-bom.csv equals
fresh copy BOM,188equal MPN aliases. canonical-after-metadata-erc.json0errors/
0warnings. schematic-canonical-final contains10drawing bodies identical to
baseline after ONLY non-rendered title timestamp removal. This does not assert
a new visual readability review. after-canonical-metadata-manifest.json records
exactly9changed childschematics and26unchanged native files. Root/PCB/settings/
libraries unchanged. Installed connector remains untouched; no PCBsave/motion.

Focused software check: `python PCB/_library_partnumber_cleanup_20261014/test_cleanup_guards.py`
PASS11/11. Native MCP checks: `export_netlist`(kicad), `export_bom`(215rows,
exclude_dnp:false), `run_erc`(0), `export_schematic_svg`(10pages), all on saved
canonical root. Read-only exported graph/BOM comparisons and35file hash checks
PASS. No DRC rerun required or claimed for the byte-identical PCB; its prior
823findings and four unassigned reservations remain open. No simulation or
hardware validation performed. Final independent canonical review requested.

This completes the canonical SCHEMATIC METADATA implementation/primary checks,
not the entire library/PCB cleanup. Keep the outstanding library/PCB-sync
acceptance boxes open. Next bounded task: source-owned PCB metadata sync on a
copy using a preservation-qualified path, without forced library refresh or
tooling redevelopment under this completed metadata release.

Final independent canonical gate GO, no blocking metadata finding. Reviewer
replayed185reference/9sheet plan and property preservation; BOM/215-146-593graph/
ERC0/10SVG/9changed-26unchanged native files and35original backups PASS.
canonical-metadata-final.json SHA256
caba89868812c03351fc805435df5f26941b776b7a5dd78641b4590766f448d4.
Reviewer software comparison `python -B -` passed; context validator
`python -B agent_harness/software/validate_context_memory.py` still fails on the
same22existing stale snapshots, not silently updated. Final status: bounded
SCHEMATIC METADATA release COMPLETE; library refresh/PCBsync/physical gates OPEN.

## 2026-10-17 PCB metadata synchronization

User requested updating the PCB after the schematic metadata release. Scope is
ONLY source-owned identifiers/datasheet/custom fields, not footprint-library
refresh, placement, routing, copper, paste, mask, nets or functional changes.
Coordinator remains sole native writer; independent reviewer is read-only.
Reuse reviewed immutable MCP candidate and cleanup helper, with no new tooling
development or installed/global changes. All211footprints/638pads/graphics and
padKIIDs/poses/nets must survive; preserve MOD3custom lands/22mask margins/
12paste windows. Four intentional unassigned reservations remain explicit.

Preflight35canonical/copy files match after-canonical-metadata-manifest.json
SHA2564709c2ad21663fbe26dc2bfd471d9c043e907785b03d62e475f33f70600c3269.
Host has no KiCad processes and neither project has lock files. Original35file
backup still available; main/copy board baseline8ea702.... Fresh helper guard
tests11/11PASS. No design mutation yet in this stage.

1. Preview source sync on exact disposable board; permit update-only existing
   refs with unchanged footprint binding/values/pad-net map and poses.
2. Apply exact reviewed revision on copy; compare every physical pad/graphic,
   save only after preservation checks, close/reopen and verify saved metadata.
3. Native DRC/sync-NOOP check; independent copy gate before canonical mutation.
4. Preserve bound copy proof/original preimage; apply same qualified source-sync
   path to main, save/reopen, full readback/DRC and final independent review.
5. Update task/build log/tracker with exact scope/results and unresolved holds.

### Actual copy result: refused, canonical NOT updated

Copy preview ready at revision44bc3b2eaa15dab223fdafa646db402a662d42e7f778f8e8da6b498efb3e4ce1:
211existing-footprint metadata updates, no adds/replacements/pad reassignments,
four expected unassigned references. Primary and independent preview checks
preserve values/poses/pad-net maps; metadata equals the saved source export.

Actual copy-source-apply-20261017.json returned status:conflict before commit:
"native staged footprint C1 metadata differs from the planned transfer";
native staging was dropped, zero changes applied, no save_project call. Saved
copy/main boards remain8ea702..., all35copy and35canonical files match the
preimage. Independent reviewer NO-GO for canonical; failure artifact SHA256
6657789bfd927f153283c6c82f3b6c865d0e66183a0093065ac8ecd0c25c8c1d.
No retry or additional tooling repair/build attempted. Existing tool catalogue
has no other Konnect PCB custom-property writer. Installed/global tools unchanged.

Native UI was observed only (including an attempted non-applying F8 preview);
no UpdatePCB action or save was performed. Foreground activation failed with
"foreground window did not report a process id"; further GUI input stopped.
Task-owned disposable editor PID16312 may still be open; do not confuse it with
the canonical project. No source or PCB native-file editing fallback was used.

Next requires a bounded user exception to the Konnect skill's MCP-only mutation
rule to trial KiCad's own native UpdatePCBfromSchematic on the disposable copy.
If allowed and UI is available, keep replacement/deletion/relink options OFF,
inspect proposed changes, then verify saved/reopened physical identity/geometry,
metadata and DRC before touching canonical. No library refresh is included.
PCB sync remains INCOMPLETE; yesterday's canonical schematic metadata stays
complete and unchanged. No DRC run or fabrication/hardware readiness is claimed.

### Native KiCad exception approved

User explicitly approved native KiCad GUI UpdatePCBfromSchematic after the
MCP path failed. This is a bounded exception for this copy-qualified metadata
sync only, not native-file text editing, library refresh or a persistent skill/
permission change. Continue using MCP/exported evidence for readback. Current
host process check finds no KiCad editor, confirming the prior normal-close
request completed after its immediate window-list snapshot. Saved preimages
remain guarded; use exact COPY hierarchy first.

### Native copy qualification (2026-10-17)

The native updater requires editors opened from the project manager, not two
standalone editors. Its first non-relink preview proposed188duplicate additions;
that preview was NOT applied. Reference relinking resolves the old extra root
UUID prefix one-to-one for188existing footprints. The corrected saved report
`native-copy-relink-preview-20261017.txt` proposes211field transfers with no
footprint add/delete/replacement or pad-net reassignment. Replacement, deletion,
lock override and removal of unmatched fields remained OFF.

Applied that native preview on COPY only. KiCad also cleared the20test-pad
exclude-from-position attributes. Selected exactly TP1–TP20 by their stable
KIIDs through MCP, verified the exact20selection, restored only the common
Exclude From Position Files checkbox through native Properties, then saved.
Saved copy SHA256:
`0fdf3fb464a94721e89851272688d54e914e18002573c41c478b1fbc277248e3`.

Closed and reopened the copy normally. `native-copy-reopened-20261017.json`
passes the full physical guard against `copy-source-preview-20261017.json`:
211footprints/638pads, pad UUIDs/geometry/drills/layers/nets, positions/rotations/
values and ALL footprint graphics are equal. Copper/mask/paste/outline SVG
bodies are exactly equal after removing only export-title filename/timestamp.
Saved placement CSV contains exactly191non-TP references, zero test pads.

Saved native DRC is624findings:474unrouted errors,146library mismatch warnings
and4known unassigned reservations (K2,RPRE1,J7,J11). All199field mismatch
warnings are removed; no other parity or physical DRC finding is introduced.
This is metadata parity evidence, not routing/fabrication acceptance.

Copy hash comparison shows no schematic/library/.prl change. Native KiCad10
also adds default keys to `.kicad_pro`: four new ERC warning categories,
annotation method/sort defaults, hop-over default, reuse/used-designator and
empty variants defaults. Read-only last-resort settings diff confirms no
existing configuration value was changed. No direct native-file edit was used.
Main35-file preimage still matches the pre-update manifest. Independent copy
gate and subsequent main application/readback are separate acceptance steps.

Independent copy gate: GO. Reviewer additionally proves all211footprint UUIDs
from saved native DRC exactly equal the baseline preview KIIDs, with no missing
or additional identities. Reopened evidence SHA256
`15a09ed121c67bc1d1c388b3e4788e0a3f55ca81f7096f036551b54296f5f1ed`.
Native defaults were accepted explicitly as serialization additions only; final
main gate remains required. A hidden task-owned project-manager startup
(PID22260, exact main project, no window/no edits/35preimage hashes unchanged)
was stopped. Launching the pre-existing app through desktop automation then
opened the main project normally. No tooling/configuration repair was made.

### Main native update applied and saved

Main native preview is byte-identical to the accepted copy preview (SHA256
`ecc5b82b1b8f868cf93c825ddc0399ba7396ce4350b400faf9d180a5767c6738`).
Applied through the native dialog with exactly the same reviewed options.
Restored only the20test-pad position exclusions after exact KIID selection;
the desktop briefly reported an unresponsive editor, which recovered before
the successful checkbox edit. No force-close, tool rebuild or file rewrite
was used for the unsaved main editor. MCP save then completed successfully.

Saved main board SHA256:
`a66a48c92734ac0137cbce4112dca64888c50b07bf94f0e7b67bc0a0c4e3ca77`.
Main position CSV exactly equals the qualified191non-TP copy output; main
copper/mask/paste/outline SVG body equals baseline. Main saved DRC624 has the
same474unrouted+146library+4intentional-unassigned findings, no field mismatch.
Fresh main ERC0errors/0warnings. Main `.pro` bytes exactly match the accepted
copy's nine default-path additions; all33other guarded native files unchanged.
Main saved, closed and reopened normally; `native-main-reopened-20261017.json`
full physical readback and the final independent gate remain to be accepted.

Do not call a repeat native update an unconditional NOOP: the20intentional PCB
test-pad exclusions differ from symbol defaults and would again be cleared.
Retain them explicitly; four footprint-free reservations are also intentional.

### Final bounded metadata acceptance: COMPLETE

Main `native-main-reopened-20261017.json` completed with no failure; SHA256
`c2c243aa34acb772c15a5a7b71e926035f125ed2d9cdff7f6610261af4d92f36`.
Primary full comparisons pass against both original baseline and qualified
copy:211footprints/638pads and ALL returned footprint graphics are equal,
including pad/artwork identities, poses, geometry, drills, layers and nets.
Independent reviewer additionally verified all211footprint UUIDs in saved DRC
against the baseline preview. Final independent gate GO, no blocking finding
within this metadata-only scope. Native editors and manager closed normally.

Verification executed:

- `python PCB/_library_partnumber_cleanup_20261014/test_cleanup_guards.py`:
  PASS11/11; no helper/tooling changes made in this native fallback.
- Pinned `cleanup_mcp.py --action snapshot --canonical` on the exact reopened
  main: complete, full physical and all-graphics comparisons PASS.
- Konnect `run_drc`, saved source:624findings,474unrouted+146library+4known
  reservations; no199field mismatches or new physical finding.
- Konnect `run_erc`:0errors/0warnings; source schematic hashes unchanged.
- Konnect `export_position_file` and `export_svg`:191non-TP placement rows
  exactly equal copy; copper/mask/paste/outline bodies exactly equal baseline.
-35native preimage/hash comparison: exactly PCB+accepted native-default `.pro`
  serialization changed,33other files unchanged; original backups retained.
- `git -c safe.directory=D:/Kartik/Projects/AMR diff --check -- docs/project/AMR_project.md`:
  passed, with only the existing LF-to-CRLF advisory. No global Git setting edit.

This closes source-to-PCB METADATA sync only. Library refresh remains deferred
because the qualified physical-preserving library-update path is not available;
146library warnings are retained openly. MOD1 assembly identity, D6/D9drawing,
custom footprint/process/current/inrush/fuse/BMS/thermal/connector and firmware
holds remain. Next work is footprint/library qualification and actual placement/
power-routing design for the staged converter/support blocks. No simulation,
energizing, motion, purchasing, fabrication or hardware acceptance performed.
