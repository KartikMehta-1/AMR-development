# Custom-pad transfer and PCB-A integration plan

> **For agentic workers:** Use test-driven-development and systematic-debugging. One isolated connector implementer, one independent read-only reviewer; coordinator owns native operations and project documentation. No recursive delegation.

**Goal:** Transfer the selected USB and Orin converter circuits onto PCB-A without losing copper/paste geometry or weakening exact schematic identity checks.

**Architecture:** Extend Konnect's typed footprint creation for the exact filled-polygon custom pads used by the selected USB module. Preserve the completed root-identity repair. Qualify an immutable candidate on a disposable PCB-A copy before any canonical transfer.

**Tech stack:** Konnect0.13.0 source clone, Rust1.96.0, KiCad10.0.6 native IPC, actual MCP stdio dispatch, native exports.

**Spec:** User approved this continuation after the identity-repair handoff. Circuit/inventory contract: `pcb-a-direct-converter-integration-20261013.md` and `PCB/_direct_converter_integration_20261013/pending-physical-handoff.md`. Previous repair evidence remains in `konnect-identity-repair-20261014.md`.

## Constraints and ownership

- The isolated clone is `PCB/_konnect_identity_repair_20261014/konnect-src`, published baseline6bbe3e4f890ba1d37c0e5d5f38ccd03d90958c9e, branch codex/amr-identity-repair. Preserve its existing pcb_sync.rs repair and21identity regressions; no reset/stash.
- Implementer write set: konnect-ipc/src/types.rs, konnect-ipc/src/client.rs, konnect-core/src/tools/pcb_components.rs, konnect-core/src/tools/pcb_sync.rs, mechanical constructor defaults only in pcb_board.rs and konnect-ipc/tests/mock_server_test.rs. Byte-identical native fixture copy/provenance and LOCAL_CUSTOM_PAD_REPAIR.md are allowed. No proto/dependency/refactor/global-install changes.
- Coordinator owns this packet, tracker/build log and separate evidence/client helpers. Reviewers are read-only. Everyone preserves others' edits.
- All native KiCad mutations use Konnect MCP; no native text rewriting. Copies/backups are permitted. No circuit, footprint-source geometry, rating, safety, UI, BOM filtering or firmware change.
- PCB-A is currently190footprints/zero tracks; target211 replaces MOD2/MOD3 and adds21support parts. F6->MOD2->RSH3->J4 and F8->MOD3->U9->RSH4->J6 remain; all other placements/artwork and shared return remain.
- Custom polygons stay pad-local; pad position/angle follow KiCad's typed board-space contract. Preserve all22pad numbers, four custom anchors/polygons, roundrect geometry,0.05mm pad mask margin,12paste polygons, layers and nets.
- Unsupported primitives/options, malformed polygons and unrepresentable settings refuse before mutation. Creation/readback mismatch must revert the complete native commit, not report success or use a file fallback.
- No purchasing, fabrication, energizing, robot runtime, commits, publication, installed connector replacement or personal-memory updates.

## Review focus

1. Pad-local primitive coordinates must not receive a second footprint transform.
2. Copper/paste/mask settings must survive native save/reopen, not just mock encoding.
3. Unsupported or malformed geometry must cause a non-mutating refusal.
4. Partial creation or geometry readback mismatch must roll back the whole sync batch.
5. Existing identity/artwork/net preservation and ordinary-pad behavior must not regress.

## Task1: Typed transfer implementation

**Interfaces:** Extend existing IpcPadDefinition and extract_pad_definitions/typed footprint construction; preserve existing public MCP arguments. Add structured geometry readback sufficient for independent source/placed comparison.

- [x] Write and run failing custom polygon/anchor/mask/paste/frame tests before production changes; retain the RED transcript.
- [x] Implement filled gr_poly support with exact finite coordinates and strict unsupported-content preflight. Retain existing recovery/identity gates.
- [x] Test nonzero rotation/translation, pad/footprint frames, all four module power pads, paste/mask preservation, malformed/unsupported refusal, ordinary pads and served apply/rollback.
- [x] Run focused tests and21identity regressions; record source diff/hashes.
- [x] Independent scoped code review for specification and quality; resolve load-bearing findings through the same implementer.
- [x] Full locked workspace suite, format/diff checks and build. Preserve the existing unrelated Windows clippy finding as a reported failure, not a suppression.
- [x] Pin a NEW immutable custom-pad candidate after builds, verify before/after hashes in every live probe. Do not overwrite the old identity candidate.

## Task2: Actual disposable-copy transfer

**Interfaces:** Actual update_pcb_from_schematic dryrun/apply with its exact expected_plan_revision. Existing saved188-footprint copy has only obsolete MOD2/MOD3 removed; its original190-footprint backup is retained.

- [x] Reconfirm canonical/copy/library hashes, exact open-document binding and copy baseline before mutation.
- [x] Dryrun candidate and inspect complete coverage/diagnostics/change set; accept only the specified23new footprints and intended metadata/net delta.
- [ ] Apply through MCP to the COPY only. Read back all211footprints, pads/nets/custom geometry/paste and unchanged retained identity/pose/artwork.
- [x] Save, close normally, reopen and repeat readback/export/ERC/DRC/parity checks. Report intentional unrouted findings and any library/parity mismatch separately.
- [x] Independent converter geometry/graph review; no readiness claim from tests or previews alone.

## Task3: Qualified canonical handoff

- [x] Only after Task2 qualifies, make byte-verified canonical backup and ensure no schematic editor holds current sources.
- [x] Deliberately replace only obsolete MOD2/MOD3 through MCP, preserving all other placements/artwork. Fresh exact-revision sync, save/reopen and repeat inventory/geometry/net checks (exported coverage and residuals below).
- [x] Audit native project/default changes; no ignored rule or compatibility hold is silently accepted. If unresolved, leave canonical promotion unapplied and record the exact hold.
- [x] Update task/tracker/build log with applied versus pending work, exact test results and next physical-layout gates. Keep routing/current/thermal/process/startup/backfeed/hardware holds explicit.

## Final status and validation

**Direct converter transfer phase COMPLETE for canonical staging only.** The
main board is saved and normally closed at211footprints; backup retained.
Independent final canonical save/reopen review PASS for211FP/638padUUIDs,
618numbered padnets/146net593node graph/20converter graphics.188old placements
remain unchanged; only23approved new-part parking translations were applied.
All32schematic/library manifest files unchanged; main.pro/.prl remain exact
backup bytes after final closure. Installed connector unchanged. No robot
runtime, hardware, firmware flashing, purchasing, fabrication or simulation.

Exact software checks observed:

- `cargo +1.96.0 test -p konnect-core --locked --lib custom_pad -- --nocapture`:
  14passed; preflight/corruption/rollback negative-control evidence retained.
- `cargo +1.96.0 test -p konnect-core --locked --lib identity_repair -- --nocapture`:
  21passed.
- `cargo +1.96.0 test --workspace --locked --no-fail-fast`:2307passed/0failed/
  45ignored/39summaries, exit0. Ignored native/E2E are not claimed run.
- `cargo +1.96.0 fmt --all -- --check`, `git diff --check`:PASS.
- `cargo +1.96.0 clippy --workspace --locked --all-targets -- -D warnings`:
  FAIL101solely pre-existing Windows REPLACED_BINARY_CHILD at meta_tools.rs862;
  no new suppression or unrelated fix.
- `python -m unittest test_copy_evidence test_copy_snapshot`:10passed, exit0.
- `python verify_copy_evidence.py custom-pad-canonical-apply.json custom-pad-canonical-current.net --reopened custom-pad-canonical-reopened.json --parking converter-parking.json`:
  PASS, final evidence custom-pad-canonical-final-check.json. Execution directory
  PCB/_konnect_identity_repair_20261014; all inputs are generated JSON/.net.
- Actual pinned MCP `update_pcb_from_schematic` preview/apply used exact revision
  0808b73ddc584a194d217a7679ceac8a5bc277f63d03cf439d4cc87363deb8c1;
  final preview NOOP. Actual request/response records preserve exact args.
- MCP `run_erc` canonical root/info:0findings. `run_drc` saved canonical:
  474unrouted errors,146library warnings,199field warnings+4approved missing
  footprints; no physical design error. Native exports and hashes retained.

## Next bounded engineering task

1. Geometry-preserving library/MPN/datasheet reconciliation, especially11new
   missing-MPN fields(C50-C58/MOD2/R90); do not mass-refresh188old footprints.
2. Deliberate Orin/USB power-loop placement inside PCB-A, then quiet feedback,
   Kelvin sense, returns, module/mechanical/sample-fit and harness constraints.
3. Before routing/pours: explicit current/voltage/thermal/stackup/clearance/width/
   via/zone choices; enable/review newly defaulted off-center-via/tuning rules
   for their applicable stage. Do not treat default netclass as qualified.
4. Preserve pack/current/relay/converter/U9/inrush/OV/backfeed/process and
   firmware-readiness holds. Only after layout/routing and independent full
   review may fabrication/hardware acceptance be considered.

No new user choice is needed to begin this bounded cleanup/placement work.
New converter parts are outside-outline temporary staging; nothing asserts
functional placement, routing or fabrication completion. Retained artwork,
parentUUID/lock and complete custom-field values were outside exported review
coverage; this limit remains explicit, not a blanket preservation proof.

## Progress ledger

Final independent canonical review PASS and normally closed editor41512.
Final board SHA8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52;
.proc738c9bc640cc6d85e2e9aa3fc19824d9cd155d71422a6e45927867e8c6b7642;
.prl9b1ed46eb0270704761d6fa2be2b2633f426f85dadb1deb9ede4229e42402c58.
Source32unchanged; installed binary09969...4f2c unchanged. Earlier ledger entries
below are checkpoints, superseded by this final status, not current blockers.

Latest canonical saved checkpoint: main PCB-A211FP saved/closed normally and
reopened; full primary canonical persistence check PASS. Board SHA
8ea702ffee5dbb968ba6c6210df59c4ab01e0dde07c79644fbc4e398ac5a1b52;
snapshotSHA84c7f8259520ef0c190d6a3ea541222a8749e0e78f26dd35de498212fc2b72f2.
Fresh main native export215components/146nets/ERC0; candidate syncNOOP.
Saved DRCexactsame asqualifiedcopy:474unrouted errors,146library warnings,
199field warnings+4approvedunassigned. Main native pastedetailPNG byte-identical
to independently accepted copyPNG(SHAcf86680055e1645b6fa98261d4b1e479410dc2ebf84b1f696ec8371625d8790c).
WholeSVG byte/serializedXML equality was false; it is not claimed identical.
Main.pro/.prl at reopen remain byte-identical to backup; allschematic/library
bytes are unchanged. Independent finalcanonical review/normalclosure audit pending.

One main readback attempt immediately after reopening refused because the exact
board was not yet addressable during startup. It made no mutation; explicit
state reconfirmation after native checks allowed a successful read-only retry.
The earlier test-client sandbox attempt similarly refused with IPC access_denied
and no native mutation; subsequent host-account calls used the exact same pinned
binary/config. No file fallback or hidden retry of uncertain writes occurred.

Latest main-board checkpoint: native backed-up canonical transfer APPLIED,
211FP/23additions/6metadata updates/7net aliases. Exact main preview after two
obsolete adapters were removed had identical reviewed plan revision0808...eb8c1.
Primary canonical live check PASS for all618numbered padnets, converter geometry
and all188retained poses/568pad records. Only23new parts are being parked using
the same reviewed staging map; canonical save/reopen/final DRC remain pending.
Evidence custom-pad-canonical-apply.json/custom-pad-canonical-live-check.json.

Independent final-copy gate explicitly ELIGIBLE FOR CANONICAL STAGING ONLY:
211FP/638padUUIDs/activegeometry/nets persist,188old placements unchanged,
MOD2/3all20graphicUUID/localgeometry persist. Native SVG independently verifies
12central filled zero-stroke paste windows; native PNG inspected PASS. Fields
not exposed by the queries(retained full artwork/parentUUID/lock/customfields)
are not falsely marked verified. Task2's all-artwork checkbox remains incomplete
for that narrow evidence limitation; it is not a demonstrated mutation or a
blocker to staged-only transfer under preserved writer/native parity checks.
Warning detail:199field warnings=183missing fields+16blank datasheets, plus4
unassigned footprints. Eleven new missing MPNs C50-C58/MOD2/R90 are explicitly
metadata/BOM debt. Fresh matching/net/pad checks do not waive it.

Latest COPY checkpoint: saved, closed normally, reopened twice. Final parked
board SHA6c4de441041d62404bbde19cccca6a6ea54f35c8ef1ea36438db03bf21771e81;
snapshot custom-pad-copy-staging-reopened.json SHA d3edd8f12155276d8102ecee7fabe90c6fdbba1e8d38dfb6ee769019f2ae8366.
Primary full inventory/pad-net/geometry/paste persistence checker PASS.
Native F.Paste export and inspected mod3-native-paste-reopened.png show filled
12exposed-pad windows plus the intact perimeter lands. No stencil qualification.

Native DRC found17short/clearance errors from generic sync positions overlapping
MOD2 with old F2. Ruling: move ONLY23new footprints to explicitly separate
temporary staging(converter-parking.json) and repeat save/reopen; existing188
placements remain unchanged. This is outside-outline parking, NOT functional
power-loop placement or a larger-board proposal. Cost if wrong: poor later
layout/thermal outcome; actual engineering placement remains a required task.
After parking:0physical design errors;474unconnected errors;146library mismatch
warnings;203parity warnings(199missing symbol fields,4approved unassigned
K2/RPRE1/J7/J11). No wrong-net or ambiguous identity finding; fresh sync is NOOP.
Library/MPN metadata reconciliation is a named follow-on gate, never ignored.

The first persistence checker stopped on native pad order/default initialization:
inactive chamfer/corner ratios and zero-dimension SMD drill metadata changed,
not active copper/drill geometry. Comparisons now sort by stable UUID and normalize
ONLY these inactive settings; active roundrect ratio/drill dimensions are guarded
by negative tests.10helper tests pass. The next stop was status NOOP(legitimate
empty plan), corrected to accept NOOP/READY only with zero changes/diagnostics.
Native sources/geometry were not edited to satisfy these evidence corrections.
Earlier parked-live check's `save_reopen_verified` field is a comparison against
an input snapshot, not itself proof of closure; actual final closure/reopening
is recorded here and in the final snapshot separately.

Canonical .pcb/.pro/.prl backup made byte-identical in
canonical-before-qualified-transfer. Canonical is still190FP/910f...2aa4 at this
checkpoint; independent final-copy qualification and canonical application remain
pending. Canonical-mode helper requires successful fixed-copy save/reopen proof,
unchanged saved-copy SHA and unchanged schematic/library source manifest before
even binding the main board.10helper tests pass, including refusal without
copy qualification. No arbitrary native path or global connector change.

2026-10-14 resumed native checkpoint: actual COPY transfer now APPLIED, unsaved:
211footprints,23additions,6approved source-field updates and7output-alias pad
reassignments. All188retained poses/libraries/padUUIDs/other pad geometry remain.
Generated evidence checker PASS:618numbered pad nets match fresh native schematic
export(215components/146nets), four custom power-pad polygons/anchors and all22
mask margins match;12paste polygon outlines match within2nm native normalization.
Graphic query does not expose fill/stroke; native export is still required.
Evidence custom-pad-copy-staging-apply.json and custom-pad-copy-staging-live-check.json.
Saved copy staysb03c...472c and canonical910f...2aa4 because save is deliberately
deferred until independent evidence review. No routing/placement qualification.

New source gate: independent staged-response review PASS for copy only;
14focused/21identity tests pass; locked workspace2307passed/0failed/45ignored,
39summaries, exit0. Strict Clippy still fails solely on old Windows constant.
Third immutable candidate target/custom-pad-candidate-staging/konnect.exe,
SHA9e70b09845727694a96c1b27a2b4bddec79826fcbdb37221e47f17fa88feabab,
fresh literal-hash-gated preview/apply. pcb_sync SHAa02bf4182a97268c4f2e4f826164407bdab08b843dae89fd8e60d8f12bbb1a31;
client SHAa6cfbaa7c1caa7d9d2b3bfd36822e18bea0227f2af12ee353790327b7ca08013.
Residual source test gaps are actual post-PUSH transport/status failure injection
and mixed multi-chunk mocked transaction; actual JSON-RPC copy batch now succeeds.

Ruling: close configuration-only HOLD for unrouted staged migration, not routing
or fabrication. Independent reviewer verified current .pcb/.pro/.prl hashes and
all31new JSON paths against the original backup; existing constraints/severities
are unchanged. The two added ignores match KiCad10.0.6 native defaults and have
no current track/via/tuning coverage. Explicit follow-on: review/enable off-center
via check before routing, tuning geometry check before any tuning profile, and
qualify zone thermal/minimum-thickness/island settings before copper pours.
No waiver, default netclass sizing qualification or config edit occurred.
Cost if wrong: inappropriate future routing settings; these remain named gates.
Source https://raw.githubusercontent.com/KiCad/kicad/10.0.6/pcbnew/board_design_settings.cpp.

The current copy helper's read-only inspect mode and defer-save mode have six
software unit tests passing(snapshot/recursive comparison); each new helper
was first run RED for missing function/module before implementation. The first
evidence run stopped on absent graphic `type`: the native query reports `kind`
and omits fill/stroke. Corrected schema normalization explicitly discloses this
evidence limit, not invented default values. No native geometry was changed.

Live apply outcome: safely REFUSED/DROPped, not applied. COPY saved bytes remain b03c...472c and authoritative IPC inventory remains188; canonical bytes remain910f...2aa4. Result custom-pad-copy-apply.json records the failed actual JSON-RPC request and before/after hashes. Geometry guard saw MOD3 missing while the commit was open. No file fallback, approximation or save occurred.

Ruling: qualify staged native serialization before commit, then verify committed board after commit. Official KiCad10.0.6 api_handler_pcb.cpp456–504 serializes each newly deserialized object into Create/UpdateItems responses before queueing Add; GetItems517–670 iterates committed board footprints and cannot prove pending additions. The earlier mock's immediate visibility was incomplete. The cost if wrong is a refused/reverted disposable transfer or explicitly uncertain post-commit outcome, never a silently accepted missing footprint. Do not remove geometry verification or claim post-commit failure as zero-applied preflight.

The resumed implementer is now the sole CODE writer for this additional staged-visibility fix (pcb_sync.rs/client.rs and narrowly required existing mock tests); primary stops Rust edits and remains sole native/document writer. All earlier passing tests/source/candidates are retained evidence, not live-transfer acceptance. New report LOCAL_CUSTOM_PAD_STAGING_FIX.md. New tests must model invisible pending items, native serialized response geometry, missing/corrupt response DROP, and post-commit verification. Independent recheck/full-suite/new immutable candidate and copy save/reopen are still required.

Final source gate: both independent findings addressed and rechecked PASS. Duplicate-field RED retained;10focused tests pass. Registered-tool rollback mutation control fails specifically with PUSH1 instead of DROP2 when verification is deliberately moved after commit; safe branch restored, source SHAce145b0ead5ecabeae3bc9002d3afacdb8ae73d7f7da9fb86772268c10c7fa7f. pcb_components SHAd77aaf0a4f4cde995757739750c1bcdd94063ca0ebcbb73b8cc57e0b4bf1b90b.

Fresh final workspace suite exit0:39summaries/2303passed/0failed/45ignored. Final strict Clippy exit101 ONLY pre-existing Windows REPLACED_BINARY_CHILD at router/meta_tools.rs862; the new initializer finding is removed, not suppressed. Final candidate build exit0, immutable target/custom-pad-candidate-final/konnect.exe SHAeb8b42dafc6a32ef4c2677dcea5e1f2fc0e834a6d5900c616e91b820fa1984ef. Hash-gated actual COPY preview again READY0diagnostics/23additions/6updates/7pad reassignments, exact revision0808b73ddc584a194d217a7679ceac8a5bc277f63d03cf439d4cc87363deb8c1. Candidate1 remains superseded preview evidence, not final source.

Disposable copy backed up as before-custom-pad-apply.kicad_pcb, verified SHA b03c...472c. Actual copy apply has been started through MCP after source/revision gates; result pending. No canonical application or readiness claim.

2026-10-14 implementation checkpoint: the initial eight custom-transfer tests and21identity tests pass in a full workspace run:39summaries/2301passed/0failed/45ignored, exit0. fmt/diff checks pass. A new field-initializer Clippy finding was fixed without behavioral change; full recheck remains pending alongside the old Windows unused-constant failure.

Candidate1 is immutable at target/custom-pad-candidate/konnect.exe, SHA204edf5df2cd6d04114d49293d26a5549b765bf5641b93ea89a6a455ca0d5663. Its actual sole-live-COPY preview is READY with0diagnostics:23exact additions,6existing source-field/net updates(C30,R43,R45,RSH3,TP14,U9),7pad reassignments,4intentional unassigned parts. Saved copy/canonical bytes preserved. Evidence custom-pad-copy-dryrun.json. This is NOT applied integration or final-source qualification; later fixes require a newly pinned candidate.

Independent reviewer identified a P2 preflight gap for duplicate polygon fields/extra atoms, and missing served rollback coverage. Duplicate-field regression reproduced RED before the multiplicity/arity fix. A registered-tool sync test now injects lost copper and requires DROP/no PUSH/full baseline restoration; its compile/run and mutation control are pending. The reviewer found no additional confirmed geometry-transfer defect. Canonical remains190FP; the disposable copy remains188FP and is open in task-owned pcbnew25836. No global connector replacement, routing, hardware or fabrication action.

The first polygon vertex test expectation was corrected after independent fixture-text inspection: pad1 first vertex is(-.7,-.4), not(-.7,-.25). Initial failure and the original RED transcript remain retained; no source geometry was changed. An initial test accessor compile error was corrected before its confirming guard RED run. These corrections are not hidden as production fixes.

2026-10-14 continuation: specialist session failed with workspace credit error before production edits. Coordinator takes over the SAME bounded write set using executing-plans/TDD; independent review remains required before canonical application. No duplicate specialist work is dispatched. Fixture copy SHA2c05b003169d8f8267cabc898fc02c4cdcf39eb48403cb0d6865f0c11b5fe7bf equals the selected source. First focused RED run:2tests/0passed/2failed, missing custom support and omitted ordinary-pad margins. Transcript target/custom-pad-red.log. KiCad10.0.6 PADSTACK constructor defaults CUSTOM_SHAPE_ZONE_MODE::OUTLINE (padstack.cpp39–44), permitting exactly the supplied outline option; convexhull must refuse.

2026-10-14: canonical board SHA910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4; saved188-footprint disposable copy SHAb03c0f776c46c797e71eca9fa71d15c5d9ce51a7ddf5aab8f31c8639a0fd472c. Both reconfirmed unchanged. No editor is currently addressable at the configured endpoint. Current repository changes are preserved.

Ruling: Use typed custom-pad transfer rather than full-footprint string import. Exact official KiCad10.0.6 source implements ParseAndCreateItemsFromString as document validation followed by an empty response; the typed PadStack does serialize/deserialise custom_shapes and custom_anchor_shape. The cost if wrong is a refused/reverted copy transfer, not approximate power lands or canonical corruption.

Preflight: Task1's new typed fields feed Task2's existing sync; Task2 acceptance gates Task3. The single implementer owns all code spanning those interfaces. No source geometry mutation is required. Previous identity repair is complete and must not be reimplemented.

Source evidence: https://raw.githubusercontent.com/KiCad/kicad/10.0.6/pcbnew/api/api_handler_pcb.cpp (handler1851–1864), https://raw.githubusercontent.com/KiCad/kicad/10.0.6/pcbnew/padstack.cpp (unpack172–218/serialize561–657), https://raw.githubusercontent.com/KiCad/kicad/10.0.6/pcbnew/pad.cpp (effective shape1195–1205, anchor3043–3067).
