# PCB-A netclass grouping — saved and verified

2026-10-20. User requested class creation and assignments after selecting PCB
Power fabrication AND assembly, four copper layers and a <=200 x 200 mm assembly
board-size constraint. User confirmed KiCad saved/closed before project writes.
Primary owned all CAD/config/docs writes; narrow electrical review was read-only.

## Applied scope

- 16 new purpose classes plus untouched Default. 117 exact board-net assignments;
  27 intentional no-connect nets left Default. 144 current board nets total.
- Every new class retains existing 0.20 mm width/clearance and 0.60/0.30 mm
  via/hole as GROUPING PLACEHOLDERS. Not a current-rating or power-routing approval.
  Power, return, safety-coil and switching classes explicitly named UNSIZED.
- Separate input/output groups for arm, Orin, USB and logic. One shared return;
  no ground split. Kelvin power pads and sense terminals classified separately.
- Exact full names preserve native hierarchy prefixes and literal `{slash}`.
  No broad patterns silently capture future nets. Two schematic-only reservations
  PRECHARGE_R_IN and J7.1 NC are absent from board, not omitted assignments.
- [Complete human-readable assignments](../../../PCB/PCB_A_NETCLASS_ASSIGNMENTS.md).
- The 240 x 180 mm outline was NOT resized; re-layout to fit <=200 x 200 mm,
  assembly rails and final vendor package/panel acceptance remain pending.

## Evidence and checks

- Hash-verified recursive native backup: `PCB/_netclasses_20261020/backup/`.
- Isolated project trial established class/assignment persistence and no unrelated
  project-key changes before canonical application. No footprint/library refresh.
- All writes through Konnect create_netclass / assign_net_to_class, serialized.
  All 16 creations and 117 assignments returned applied. Saved get_netclasses
  independently matched every117 intended net to exactly one intended class,
  zero orphan/unmatched patterns. Readback retained in task-local JSON.
- `node PCB/_netclasses_20261020/verify-project.cjs`: PASS. Default unchanged;
  all intended settings/assignments present; all other project keys unchanged;
  only `.kicad_pro` changed among backed-up native files. Initial helper check
  falsely compared API trace_width to native track_width; corrected key mapping
  after direct inspection, then reran successfully. No design fix was needed.
- Saved-file native DRC:624 total =474 unrouted errors,146 library warnings,
  four reserved parity findings, same previously recorded counts. Full JSON
  `PCB/_netclasses_20261020/after-drc.json`; output display limited to two items.
  No live save/geometry mutation performed during DRC.
- Board SHA256 unchanged:
  `ea0f478842da280cbe42185459d1cc2fe4ca12738ca658a734fa5dbe76a82a62`.
- Project SHA256 after:
  `4ec6ce07b4f321c8ae611e0cc06d4b1450574bbf4572470836065c5a2c58b320`.
- Narrow independent review found no blocking mapping issues. Context freshness
  checker reported pre-existing stale sources; no automatic rebaseline.
- Native GUI reload is NOT performed by primary; user should reopen their project
  to inspect Board Setup / Design Rules / Net Classes. No screenshots required.

## Next learning/design step

Confirm PCB Power's actual four-layer finished copper and dielectric stackup,
fine-pitch assembly/paste/mask acceptance and panel allowance. Derive power-route
thermal/drop/via dimensions before replacing UNSIZED settings. Do not treat these
placeholder0.2 mm widths as routes for battery, drive, arm, Orin or USB power.
No copper routing, footprint moves, ordering, fabrication release or hardware test.
