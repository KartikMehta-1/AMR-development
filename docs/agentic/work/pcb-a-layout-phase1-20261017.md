# PCB-A placement and routing preparation — Phase 1

**Goal:** Turn the approved routing approach into documented constraints and a
small native KiCad placement improvement, without changing circuits or freezing
unsupported electrical ratings.

**Authority:** Kartik: "ok, continue on development on PCB-A on kicad" after
the placement-led routing plan. No hardware, purchasing, fabrication, deployment,
new tooling development, global configuration changes or commits are authorized.

**Ownership:** Primary coordinator is the only native-design/shared-doc writer.
`layout_phase1_electrical` provides read-only electrical placement analysis;
an independent reviewer checks the resulting bounded change. No recursive agents.

**Spec:** Approved chat plan; current control architecture, connector/power
budget documents, build log and canonical native design remain authoritative.

## Baseline and isolation

Current checkpoint (2026-10-18, supersedes the original baseline/status below):
the seven native-editor poses are APPLIED and independently accepted on main,
SHA7e632e0e1033b88c4aeed3ee967e691d7f6b04edd95f1c6fb5c7c8bca8107d64.
Full reopened main evidence SHA28a7415e4ea4d705e96f51c9594339bc854c72f7005a62dbfb900f20570f93ba
and the final independent GO in this conversation cover211footprints/638pads,
204held refs, all unit maps/models/attributes/graphics and unchanged source nets.
Native DRC624 is unchanged, including474unrouted;23staged converter parts remain
outside. Physical Escape interrupted normal editor-close/final view-setting
accounting, not the accepted saved placement. No new native operation is claimed.
Current saved board/snapshot hashes were rechecked during role-workflow maintenance.

- Main PCB SHA256: a66a48c92734ac0137cbce4112dca64888c50b07bf94f0e7b67bc0a0c4e3ca77.
- 211 footprints, 638 pads, 144 board nets; schematic 215 components/146 nets/
  593 memberships, ERC 0. Native DRC: 474 unrouted, 146 library warnings and four
  intentional unassigned reservations. Metadata synchronization is complete.
- Current saved native evidence is
  `PCB/_library_partnumber_cleanup_20261014/native-main-reopened-20261017.json`.
- Only Default routing rules currently exist (0.2 mm trace); not a power rating.
- All editors/processes and project locks are absent at preflight; board hash
  matches the last accepted release. Existing uncommitted/untracked work stays.
- Use `PCB/_layout_phase1_20261017/backup-native/` and `copy/` for byte-verified
  isolation. Ruling: the active native design and dependencies are untracked;
  creating a Git worktree would omit them. Use the established exact-file
  disposable-project workflow, with no branch/repository/configuration changes.

## Write scope and invariants

- Native: only allowlisted footprint X/Y/rotation changes, copy first, then the
  same qualified change on canonical. Kartik subsequently approved the narrow
  native-editor exception recorded below after MCP metadata loss. No library refresh,
  footprint/pad recreation, source sync, tracks, vias, zones or outline changes.
- Ordinary files: this packet, task evidence/analysis, routing constraints,
  current layout-progress/build-log sections and coordinator-owned tracker.
- Hold all non-allowlisted, KiCad-locked and mechanical/connector positions.
  Obtain native saved lock evidence before naming the final move allowlist.
- Preserve references, footprint/pad UUIDs, values, nets, local pad/drill/layer
  geometry, footprint graphics, models, attributes and schematic/library files.
- MOD3 custom lands/mask/paste and all TP1–TP20 placement exclusions survive.
- F6→MOD2→RSH3→J4 and F8→MOD3→U9→RSH4→J6 remain unchanged. Four-layer/board
  outline is a provisional packaging envelope, not a mechanical/fab release.
- E-stop power cuts remain hardwired; UI motion permissions and B/C interfaces
  are unchanged. USB power does not imply routing USB data on PCB-A.
- Current/fuse/BMS/thermal/airflow/process/footprint/protection holds remain open.
  Do not invent accepted trace widths, via capacities or a fabricator contract.

## Implementation and acceptance

- [x] Confirm current source identity, user scope, editor state and ownership.
- [x] Preserve exact current native files/dependencies in verified backup/copy.
- [x] Read the proposed pilot against current connectivity and pad/courtyard
  geometry; establish the locked/held set and allowlist before mutation.
- [x] Record a zoned floorplan and branch-by-branch routing-constraint register,
  distinguishing provisional allocations from accepted ratings.
- [x] Apply the explicit placement pilot and three-pose refinement on COPY via MCP. Read back exact live
  positions and all moved pad geometry/net/identity; compare unaffected inventory.
- [x] Check placement score/hard failures, native DRC and rendered close views.
  No new physical violations; no new courtyard/edge violation is acceptable.
- [x] Save/reopen native COPY; verify persistent placement, pad/local-artwork/net
  preservation and position exclusions, then independent acceptance.
- [x] Guard original canonical preimage, apply the same bounded placement,
  save/reopen and repeat scope/preservation/DRC checks before final acceptance.
- [x] Update build log, layout progress and tracker with exact achieved scope,
  measurements/ratings still needed, and next block. No fabrication claim.

Ruling: This is native CAD placement, not application-code development. Its
test-first gate is a frozen preimage plus explicit post-placement expectations
and negative preservation checks. Any new verification code still receives
focused test-first coverage; no unrelated tooling rewrite is part of this task.

## Progress ledger

- Coordinator closeout reconciliation2026-10-18: final reviewer GO was returned
  after main reopening, but Escape stopped UI before final bookkeeping. The
  current checkpoint above and native-main-verification.json now distinguish
  accepted saved placement from pending normal editor-close/settings accounting.
  Do not treat the older pending/blocked entries below as current state.
- Next proposed batch: U4,C16,C17,R30,R31,C19,TP9,TP13. Read-only electrical
  analysis confirms their existing connectivity in the accepted saved snapshot.
  Explore quiet C14/C15 output side, establish actual court/label/body fit, hold
  the other203footprints and preserve all native metadata/TP exclusions. No
  accepted coordinates or current native-edit authority for this new batch yet.
- Native-copy final independent gate GO: reopened211footprints/638pads/all local
  graphics and expected rigid transforms,204held footprints, all211unit maps,
  157models/attrs/fields and20TPexclusions preserved. Position output191nonTP.
  Copy-local `.prl` changes are display-only; not promoted.
- Guarded35main+35backup files again, no main lock/editor. Native PCB Editor
  File > Save a Copy... (dialog titled Save Board File As) wrote ONLY the exact
  canonical `.kicad_pcb` after visually verifying the full destination and
  explicit overwrite confirmation. Main raw bytes now equal accepted copy
  SHA7e632e0e...7d64;34other native/dependency files match baseline exactly.
  Copy context closed normally. Main project reopen/final verification pending.
- 2026-10-18 continuation: all seven refined poses are saved on `native-copy/`
  through native Properties dialogs. Board SHA256
  `7e632e0e1033b88c4aeed3ee967e691d7f6b04edd95f1c6fb5c7c8bca8107d64`.
  Independent native structural review passes all211 unit maps/157models,
  attributes/20TP exclusions,204held footprints and non-footprint board items.
  The four180-degree footprints retain native upright built-in field angles;
  local offsets, content, style and visibility remain unchanged.
- Fresh saved-file `native-copy-drc.json` is baseline624; no new physical,
  silkscreen or parity finding. `native-copy-score.json` remains30/hard_fail
  solely for the same23outside-outline parts plus connector-edge deductions.
  Primary and independent reviewer pass the bounded close-view
  `native-copy-front.png`. Copy has now been closed/reopened normally; full
  read-only IPC persistence snapshot is running. Canonical is not yet changed.
- Independent ruling accepts native PCB-editor Save As of the exact qualified
  copy to the exact canonical PCB after reopened-copy GO, with35file main/backup
  preimage guard and no open main editor. This is board-only promotion, not a
  project/library/settings migration. Close the copy context and open the real
  main project, then repeat preservation/readback/DRC gates. Any unexpected native
  file delta holds. No external source overwrite or MCP geometry write is used.
- Native-editor exception approved by Kartik: "yes go ahead", in direct reply
  to the bounded placement-workflow request. This permits native GUI moves of
  the SAME seven refined footprints, copy first then canonical after independent
  preservation acceptance. It does not authorize source text edits, tool repair,
  library refresh, circuit/rule/copper changes or metadata-loss waivers.
- Fresh `native-copy/` created from the unchanged35-file canonical preimage,
  every file hash verified. Primary is sole UI/native/shared-doc writer;
  independent reviewer will check units and all unrelated structures before
  promotion. Prior failed copies remain evidence, not promotion candidates.
- Fresh `native-input-manifest.json` verifies all35 canonical/backup/copy files
  byte-for-byte before placement. Canonical remains at its recorded preimage.
- Native diagnostic `held=[]` proves no saved KiCad footprint locks. All204
  references outside the seven-part pilot are nevertheless held by task scope.
- Electrical proposal and independent courtyard replay: all seven fit the
  proven rectangle, no courtyard overlaps. Shared routing register is
  `PCB/PCB_A_ROUTING_CONSTRAINTS.md`; no netclass or copper dimension changed.
- Initial copy placement added three silk findings. It was NOT accepted. The
  revised C12/C13/C15 poses clear those labels, including C15 text that would
  otherwise be underneath the installed C14 capacitor despite possible DRC pass.
- Final copy live inventory confirms exactly seven moves. `copy-refined-drc.json`
  returns to baseline624:474unrouted,146library warnings,4reservations; no new
  physical/silk finding. `copy-refined-score.json` remains30/hard_fail due to
  the same23 outside-outline staging parts, not a whole-board placement PASS.
- Primary rendered close-view review of `copy-refined-front.png`: PASS for the
  bounded seven-part presentation. Full-board fit, thermal and routing are open.
- Copy saved and closed normally, then reopened. The first read-only snapshot
  refused during editor startup because KiCad had not yet populated its board
  filename. No mutation occurred; refusal is preserved. Fresh typed IPC proves
  the exact loaded copy before the subsequent full readback. Verification is
  running; no main move has been made at this checkpoint.
- Reopened-copy exported geometry checks PASS211/638/all UUIDs/nets/drills/local
  artwork with expected rigid moves and204held refs. However independent native
  inspection found all seven moved footprints lost their `units/unit/pins`
  blocks through live IPC serialization. This copy is NO-GO despite clean
  physical DRC; canonical remains unchanged. All157models/attrs/outline/other
  structures passed the separate native inspection.
- Bounded alternative: test the EXISTING revision-checked, closed-board MCP
  placement path on a fresh35-file `copy-closed/` preimage, never opened live.
  Close all KiCad editors normally and prove closure first. No tool/server
  changes, restart to evade a guard, direct source edit or native-GUI write.
  Any `unsafe_file_fallback` refusal is a stop requiring human reconciliation,
  not permission to retry through another client. Main can use this path only
  after copy qualification and a current guarded preimage/closed-editor check.
- Fresh `copy-closed/`35-file preimage verified, never opened in KiCad. Normal
  existing MCP placement call REFUSED before mutation: reachable background
  KiCad returned AS_UNHANDLED for GetOpenDocuments. Exact tool refusal retained
  in `closed-copy-placement-result.json`; board stillA66. No server restart,
  force-kill, direct source edit or alternative-client guard evasion followed.
- STOP: canonical35file set unchanged; initial copy remains quarantined NO-GO
  for units metadata loss. Independent geometry checks do not waive it. User
  authorization is needed for a native-editor placement exception to the
  MCP-only skill; previous native approval was metadata-specific, not this task.
  If approved, apply the same seven refined poses on a fresh copy with complete
  metadata preservation, then qualify/promote. No more tooling development is
  implied. `PCB_A_LAYOUT_PROGRESS.md`, build log and project tracker align with
  this partial checkpoint; routing constraints remain useful unaffected work.
- Final independent review: NO-GO for canonical; confirmed same units loss and
  non-mutating guarded refusal. Final35canonical and35fresh-copy file checks
  match the preimage. `final-preservation.json` records0canonical native changes.
  The ordinary documentation/evidence work is retained; native implementation
  is incomplete. No test bypass, manufacturing or hardware readiness claim.

## Validation record

- `get_component_list`, `get_board_info`, `get_component_pads` and
  `list_board_footprint_graphics`: exact copy IPC observation,211/638 coverage;
  reopened snapshot `copy-reopened.json`, failure null. All pad UUID/net/local
  geometry and204held poses pass expected rigid-transform assertions. Initial
  L4 graphics-list comparison was corrected to identity-keyed comparison; only
  enumeration order differed, not graphic content. See `copy-geometry-check.json`.
- `score_placement`: complete211coverage, proven rectangular outline,30/hard_fail
  with same23previously staged outside parts; no new courtyard/edge failure.
- `run_drc` after serial `save_project`, `refill_zones=false`,
  `sync_live_board=false`, saved-file source: refined624baseline; no new rule,
  silk or parity finding. Unrouted474is not routing progress. Copies only.
- `export_svg` and rendered close view: refined seven-part visual PASS. This
  does not review all211 placements, mechanical access, assembly or thermals.
- Independent native structural comparison (last-resort fields unsupported by
  exports): FAILseven missing unit maps, other204FPs/157models/attributes/board
  items/outline/TPexclusions preserved. This takes precedence over geometry PASS.
- `Get-FileHash -Algorithm SHA256`: all35canonical current hashes match frozen
  preimage at final check; fresh-copy attempt likewise leaves35files unchanged.
- No application code was changed; no new verification framework, tooling
  tests/build, ROS/runtime, hardware/simulation or fabrication checks were run.
  Electrical specialist's context-memory validation reports pre-existing stale
  snapshots; current sources were inspected and snapshots were not rewritten.
