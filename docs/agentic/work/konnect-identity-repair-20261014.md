# Konnect identity repair implementation plan

> **For agentic workers:** Use test-driven-development and systematic-debugging. The coordinator owns integration and documentation; the implementation worker owns the isolated connector code and tests. No recursive delegation.

**Goal:** Repair exact-root identity equivalence in a locally tested Konnect candidate without weakening mismatched-component refusal or changing PCB-A during development.

**Architecture:** Backport only the focused identity fix onto the published v0.13.0 source in an isolated clone. Normalize the requested schematic root solely for comparison, preserving saved board paths and footprint identity/pose. Exercise actual served tool dispatch before considering any candidate deployment.

**Tech stack:** Rust 1.96.0, Konnect 0.13.0, KiCad 10.0.6, native IPC and exported netlists.

**Spec:** User approved an isolated repair/test after the direct-converter integration handoff. Existing integration contract: `pcb-a-direct-converter-integration-20261013.md`. Upstream scope reference: https://github.com/mixelpixx/Konnect/issues/723 . Its unmerged implementation is not installed or assumed correct.

**Status:** Isolated identity repair implemented and tested; complete physical
transfer is still on HOLD. Installed Konnect and canonical PCB-A are unchanged.

## Global constraints

- Published baseline commit: `6bbe3e4f890ba1d37c0e5d5f38ccd03d90958c9e`.
- Candidate source: `PCB/_konnect_identity_repair_20261014/konnect-src/`.
- No canonical native design writes, global connector/config replacement, GitHub changes, commits, purchases, manufacturing or robot actions during repair development.
- All native KiCad mutations, including test designs, use Konnect MCP tools. File copies/backups are permitted; text rewriting native designs is not.
- Only the exact requested root prefix may be normalized. Foreign root/sheet/symbol and duplicate aliases remain pre-mutation conflicts. Reference-only relinking remains restricted.
- Existing UUID, stored path, pose, layer, lock, artwork and unrelated copper are preserved. Newly added paths follow the native exported representation.
- No BOM-inclusion changes, broad dependency updates, unrelated refactors or permissive fallback on malformed identity.
- Coordinator owns authored task/tracker/evidence files outside the source clone. Worker is not alone in the workspace and must preserve others' edits.

## Review focus

1. A same-reference foreign root or sheet must not be treated as the same part.
2. Rooted/root-relative aliases simultaneously present must be refused, not first-match selected.
3. Reference rename must preserve the matched footprint UUID/path/pose.
4. Reused child/nested sheet instances and on-board exclusion must bind the correct instance.
5. A successful planner test is not a live transfer or saved-board compatibility result.

## Task 1: Reproduce and repair exact-root matching

**Files:** Modify only `crates/konnect-core/src/tools/pcb_sync.rs` and narrowly required existing test/helper files; add focused test fixtures only through native/export workflows. Worker must disclose any additional code path before writing it.

**Interfaces:** Preserve public `update_pcb_from_schematic` arguments and result meanings. Obtain exact requested root from the saved root hierarchy; compare canonical identities without rewriting the source design or existing board paths.

- [x] Identify source data flow from export/saved flags through planner and mutation construction; record the failing representation pair.
- [x] Write regression tests for rooted/root-relative root, reused child and nested instances; verify an expected failing baseline before production edits.
- [x] Implement the minimal comparison fix and consistent saved-flag association; retain strict mismatch and duplicate-alias refusal.
- [x] Verify positive tests, foreign-root/sheet/symbol negatives, duplicate aliases, rename preservation, exclusion, unassigned footprint, refusal before mutation and served dispatch.
- [x] Run formatting and the complete workspace test suite with locked dependencies; report every failure or unavailable prerequisite. Do not call partial coverage a clean suite.
- [x] Build an isolated candidate; capture hashes/diff/test commands. Do not overwrite the installed executable or change Codex settings.

## Task 2: Independent review and live test gate

**Files:** Reviewer is read-only. Coordinator owns evidence under `PCB/_konnect_identity_repair_20261014/` and this packet. PCB-A stays unchanged.

- [x] Independent reviewer checks root selection, normalization boundaries, alias refusal, path/UUID preservation and regression honesty.
- [x] Run old and candidate binaries through the same served MCP reproduction, using isolated fixture/copy paths and explicit config.
- [x] Reproduce canonical failure on a complete isolated PCB-A copy, then run candidate dryrun and classify all remaining diagnostics. No apply on canonical PCB-A until repair and preview both qualify.
- [x] If preview still refuses changed footprint assignments/custom pad geometry, retain the refusal; do not broaden the identity fix to bypass it.
- [x] Record source-only versus live-copy evidence, installed-tool/canonical-board state and the next smallest authorized step. Configuration compatibility is a separate unresolved hold, not silently waived.

## Initial evidence

The previous live transfer refused 190 references with zero changes/applied operations. Canonical board baseline SHA256: `910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4`.
Current repository is dirty; edits are not reverted. Context freshness validation still reports 22 pre-existing changed-source snapshots; relevant current contracts were re-read, not rebaselined.
Normal sandbox network denied source download; approved escalated clone succeeded. Default compiler remains 1.90.0; installing the pinned 1.96.0 toolchain does not change that default or installed Konnect.

## Verified baseline and live-copy preparation

- Rust 1.96.0 and the release-CI protobuf compiler 23.4 are available. Protobuf is extracted only under the task's build-tools directory; no system PATH or default compiler change was authored.
- 35 current project/library files were copied byte-identically with source rehash checks, excluding locks, automatic history and old backups. Relative Orin/USB library bindings are preserved by the copied directory tree.
- The copy's fresh native exported graph exactly equals the final canonical export: 215 components, 146 nets and identical component metadata.
- Actual installed-binary MCP dispatch against the live COPY reproduces 190 `reference_identity_conflict` diagnostics, zero changes/applied operations and unchanged board bytes. Full response: `PCB/_konnect_identity_repair_20261014/installed-live-copy-dryrun.json`.
- Installed executable SHA256 remains `09969ec5f05600039e206acedb0b6b785528f1bced2dbe2c7f426483013e4f2c`. Canonical board SHA256 remains the baseline above.
- MOD2/MOD3 intentionally have different sheet AND symbol UUIDs in the integrated schematic. Any residual refusal for those exact replacements is legitimate, not evidence that root normalization failed. No identity-only repair may relink them by reference.
- At this baseline checkpoint, tests/source changes belonged solely to the implementation worker; independent review and candidate preview were pending. Final results follow below.

## Final implementation and validation

Only `crates/konnect-core/src/tools/pcb_sync.rs` is changed in the isolated
release-source clone. Root context comes from the requested saved root document.
Comparison strips only that exact first UUID segment. Duplicate aliases refuse;
foreign assigned identities and ambiguous reference-only adoption remain strict.
Existing footprint UUID, pose and stored SheetPath/human-readable field are
preserved. Saved flags select complete current-root instance identity rather
than the first same-reference record. Existing BOM inclusion policy is unchanged.

Source SHA256:
`19969d379cc6a972d01d70518efd357a3df7d897feb18d8b7217666666c0282a`.
The independent read-only reviewer found no confirmed production-code
regression and corroborated fixture IDs. Eligibility is for pinned isolated-copy
previews, not installation, canonical apply or fabrication approval.

Exact checks (PROTOC/PROTOC_INCLUDE point to the isolated23.4 compiler and
KONNECT_STATE_DIR points to isolated test state):

| Check | Result |
| --- | --- |
| Unchanged-production initial focused run | RED:14tests,3passed/11failed; defects reproduced before production edits |
| `cargo +1.96.0 test -p konnect-core --locked --lib identity_repair -- --nocapture` | GREEN:21passed/0failed/0ignored; coordinator rerun confirms |
| `cargo +1.96.0 test --workspace --locked --no-fail-fast` | PASS exit0;39summaries total2293passed/0failed/45ignored, including doctests |
| `cargo +1.96.0 build -p konnect --locked` | PASS exit0; isolated debug candidate |
| `cargo +1.96.0 fmt --all -- --check`, `git diff --check` | PASS |
| `cargo +1.96.0 clippy --workspace --locked --all-targets -- -D warnings` | FAIL exit101:pre-existing Windows unused REPLACED_BINARY_CHILD at router/meta_tools.rs:862; not suppressed/fixed |
| `finish_audit.py`, probe Python compile | PASS;35source files unchanged, exact test/probe/artifact hashes checked |

The final21tests include a corrected positive reused-sheet fixture literal.
An earlier invalid optional JSON null was corrected in the test client before
its distinguishing RED rerun. Neither correction is hidden as a production fix.
Served positive mutation cases use mock IPC; there is no successful candidate
live apply/save/reopen in this task.45ignored tests and other platforms are not
claimed validated. Transcripts and provenance are in
[implementer evidence](../../../PCB/_konnect_identity_repair_20261014/konnect-src/LOCAL_IDENTITY_REPAIR.md).

## Actual live-copy outcomes and remaining limit

The installed connector's190false identity conflicts reduce to only MOD2/MOD3
with the candidate. Those two remaining identities are correctly different:
the integrated schematic intentionally replaced the obsolete adapter symbols.
No sync was applied. To test the deliberate replacement separately, the
coordinator removed ONLY those two obsolete footprints on the disposable copy
through installed Konnect IPC.188retained component-list entries (positions,
rotation, layer, value, footprint identity by library/reference) matched exactly.
The original190-footprint copy is recoverable from the byte-verified
`before-adapter-removal.kicad_pcb` backup. No canonical footprint was removed.

The COPY was saved natively with188footprints; its final transfer preview reaches
exactly one guard: `unsupported_library_footprint` for MOD3,
USB_Candidates:TI_RDF0022A_MakerLand_DRAFT. Its custom power pads1/9/18/10 are
confirmed through native library readback. The typed creation path refuses
custom-shape pads. The ordinary placement/native-file fallback also prepares
typed pads before choosing its channel, so it is not a supported escape route.
No pad simplification, guard bypass or extra tool-code change was attempted.

Full workspace compilation rebuilt the shared debug executable after the first
preview. That artifact drift was detected, and the unpinned second preview is
retained as superseded evidence. Authoritative final preview uses an immutable
copy at `target/identity-candidate/konnect.exe`, SHA256
`ba88c2139824e7d38a0271e5348957b8ade1dedc0e8b90074f7f3a3cc6b594e2`, with an
expected-hash gate and matching before/after hashes. It confirms the same custom-
pad refusal and zero sync operations. The source hash remains unchanged.

The task-owned saved copy editor12632closed normally, helper exit0. Canonical
PCB-A remains190footprints/unchanged bytes;211is still the integration target,
not an applied board. Installed executable/configuration and all35manifested
current project/library sources remain unchanged. No commits or publications.

[Final audit](../../../PCB/_konnect_identity_repair_20261014/final-audit.json)
and [pinned live preview](../../../PCB/_konnect_identity_repair_20261014/pinned-candidate-after-adapter-removal-dryrun.json)
separate source/preview acceptance from the unapplied board delta.

Next proposed scope: qualified custom-pad creation or a supported native full-
footprint transfer that retains exact copper/paste geometry, then deliberate
module replacement and full copy verification. This is separate from the
completed identity fix. Project-default compatibility, current/thermal/process/
startup/backfeed and all hardware/fabrication holds remain open.
