# PCB-A remaining placement — Phase 2

Authority: Kartik explicitly approved extending the native KiCad editor fallback
to remaining placement and requested rapid design progress. No direct source-text
edits, library refresh, circuit/routing/rule changes, tool repair, ordering or
hardware action. Primary sole native/shared-doc writer; electrical specialist
owns only `PCB/_layout_phase2_20261018/analysis/*`; independent reviewer read-only.

Baseline: accepted main7e632e0e1033b88c4aeed3ee967e691d7f6b04edd95f1c6fb5c7c8bca8107d64,
211footprints/638pads/144nets, zero tracks/vias/zones, DRC624 (474unrouted,
146library,4intentional reservations). Full reopened baseline snapshot is
`PCB/_layout_phase1_20261017/native-main-reopened.json`, SHA28a7415e4ea4d705e96f51c9594339bc854c72f7005a62dbfb900f20570f93ba.

First bounded block: U4,C16,C17,R30,R31,C19,TP9,TP13;203other footprints held.
Exact poses must come from actual pad/courtyard/net geometry and fit checks.
Retain all references/UUIDs/nets/local pad+artwork geometry/unit groups/models/
attributes/TP exclusions and accepted U3 core. Use native Properties, copy first;
save serially before DRC/score/render, read back actual poses, qualify preservation
and promote board-only after guarded main preimage. Reuse full baseline and
byte-identical candidate content evidence; targeted readback and true-main context
remain mandatory. No repeated211-component IPC loop for unchanged held content.

- [x] Check live/saved preimage and isolate35native/dependency files.
- [x] Qualify first block poses, apply through native GUI on copy.
- [ ] Verify actual moved/held inventory/pads/native metadata, saved DRC/score/render. (Inventory/native/DRC/render done; score refresh deferred; baseline23outside unchanged.)
- [x] Guard and promote exact qualified board; verify true-main saved/reopened state.
- [ ] Continue remaining logic/protection and converter block placement as feasible.
- [ ] Record accepted result, unresolved rating/mechanical/fab gates and next action.

This is placement, not current/thermal qualification or manufacturing readiness.

Preflight: saved canonical7e632e...7d64 confirmed. Live inventory positions/
rotation/layer/footprint IDs match baseline211; the enabled MCP response has
nine value strings with UTF-8 mojibake (µ/Ω) compared with the accepted pinned
snapshot. No value correction or native save was attempted. Clean native editor
closed normally without unsaved prompt. Verify actual saved values/held native
structure, not this response's corrupted display strings, at acceptance.
35-file backup and35-file working copy byte verified against current source.
No source/tool patch or failed mutation path was used.

## Resumption checkpoint: native sidebar trial

Only U4 has been moved on the isolated copy: X100, Y180, rotation180,
confirmed by live `find_component` after native sidebar entry and IPC save.
Copy SHA256:49dcf3296fe0ecbe070a8a92913d057e57fee4ac34cbadeb7c3d0f4672237757.
Canonical remains7e632e0e1033b88c4aeed3ee967e691d7f6b04edd95f1c6fb5c7c8bca8107d64.
No candidate promoted. C16 selected but not moved; remaining seven proposed
poses are not applied. Electrical next-block agent stopped at account usage
limit; no next-block proposal was delivered.

Numeric clipboard entry into the native sidebar repeatedly cleared the field
without inserting digits; direct individual key presses worked. An intermediate
Y0 was corrected to180 and read back before saving. Sidebar rotation changed
field/text angles (including U4 reference180); this differs from the prior native
Properties-dialog upright-text behavior. Do not accept/promote this checkpoint
without correcting/reviewing readability and verifying native metadata/pad
transforms. Raw saved diff is confined to U4 pose, text/pad angles and serialization
ordering of its existing graphics. No circuit/native-text edit was performed.
Saved DRC requested to `PCB/_layout_phase2_20261018/u4-checkpoint-drc.json`;
result must be checked before any claim of native acceptance. Full block fit
proposal remains `analysis/proposal.json`, not evidence of applied placement.

## Eight-part block applied and promoted

All eight proposal poses now applied via native GUI and live inventory readback.
U4 visible Reference corrected to0degrees; hidden/native transformed text retained.
Independent read-only preservation review: GO for exact board91fca0eae38916d0b84685ef82f2624e38182c4b0142fcf20d058309ba145581.
All203held footprints and board-level nodes unchanged; units/models/attributes/
padlocal geometry/net assignments/values/content preserved. TP9/TP13 exclusions
preserved. Saved DRC `block-drc.json`:624total (474unrouted,146library,4parity),
unchanged baseline. Export `block-front.svg` and inspected `block-closeup.png`:
no visible block overlaps; Fabreference overlay is expected, not silkscreen.
All35canonical preimages matched manifest immediately before promotion.
Native Save a Copy promoted board-only to canonical; main SHA exactly matches
reviewed91fca0...5581. No schematic/library/project setting replaced.
True-main native reopen/context persistence check remains pending. Do not claim
overall placement closure: remaining protection blocks/converters and routing
remain outstanding, with ratings/mechanical/fabricator holds unchanged.

Persistence check completed: isolated editor closed normally; manager opened
the canonical .kicad_pro and PCB. IPC returned exactly one open board, canonical
path. Reopened211inventory confirms all8poses; U4livepads/net assignments read
back. Canonical savedSHA remains exactreviewed91fca0...5581 after reopen.
This completes the first8placement block, not the overallPhase2 or routing.
