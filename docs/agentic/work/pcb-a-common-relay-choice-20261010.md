# PCB-A common relay choice — completion packet

Authority: Kartik accepted the recommendation, then requested retry after the
2026-10-09 approval-service credit failure. That failed patch saved no files.
Resumed2026-10-10. Mode: approved source-only part-selection/documentation update.

Lead/sole writer: primary acting under electrical-design and coordination skills.
Focused reviewer: reused relay_selection_safety, read-only. No recursive delegation.
Write set: new `PCB/PCB_A_COMMON_RELAY_UPDATE.md`, `_common_relays_20261010/`
audit evidence; canonical selection, maps, relay/battery report status notes,
device budget, connector plan, issue register, build log, project tracker and
this packet. Native KiCad, firmware, role/skill/personal-memory files excluded.

## Approved result and preserved interfaces

Two separate CP1a-12V / ACP331 relays for K3/K5; J2 drive/J3 arm retain different
power connector families. K1 remains conditional CB. Current CP four-pad maps
replace K5 CPH selection; correctly generated five-leg CPH evidence stays historical.
Arm contact remains7.5V with a separate battery-fed nominal12V coil. No E-stop,
UI motion permission, restart, power-inhibit or harness pin-allocation changes.

No physical rating, F2/F9 selection, manufacturing release or purchase is implied.
Higher K5 coil current needs suppression/mushroom/thermal review and actual
arm low-load/backfeed qualification. See canonical common-relay update.

## Validation

Exact commands, from repository root:

- `C:/Users/Kartik/miniconda3/python.exe PCB/_common_relays_20261010/audit_common_relays.py`
  PASS: all14 native hashes unchanged, full graph unchanged,195 components,
  135 named nets, root ERC0, branch pad/net and coil arithmetic assertions PASS.
  This invokes KiCad9 `sch export netlist --format kicadxml` and `sch erc --format json`.
- `C:/Program Files/KiCad/9.0/bin/python.exe PCB/_common_relays_20261010/check_cp_footprint.py`
  PASS: KiCad9.0.6 parses the common CP candidate; four unique pads, positions
  and drills match the retained exact-drawing-derived candidate map.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/validate_harness.py`
  PASS16 scenarios; no runtime/hardware started.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/run_static_contract_checks.py`
  PASS. `git diff --check` PASS, apart from advisory LF/CRLF notices.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/validate_context_memory.py`
  FAIL: existing stale source snapshots; not an electrical validation failure.

Initial helper assertions failed on descriptive R5/R12 values and sheet-local
hierarchy prefixes. Fixed the helper only, recording exact existing value text
and preserving full exported-net identities as well as schematic label names;
native sources were not altered. Final audit PASS after those repairs.
Fresh all-sheet visual check NOT RUN because native design was unchanged;
no drawing/readability approval inferred from the netlist/ERC.

Context-freshness validator reports existing stale source snapshots; current design
sources take precedence over orientation-only24-ERC memory. No blanket snapshot
refresh or context maintenance was authorized/performed.

Focused helper syntax/evidence JSON/Markdown whitespace checks: PASS, including
untracked docs which `git diff --check` does not cover.

Independent focused review confirmed CP4-pad maps, all coil arithmetic, F9
exclusion of K1 and native hash preservation. Two minor findings were applied:
replace the remaining lower-table 'mixed-relay' budget reference; include the
actual100k gate pull-down below ideal clamp conduction. Native R2/R6/R13
value text verified, helper corrected, final audit PASS. At12V the illustrative
divider/clamp-model totals are2.682184W all three coil/gate inputs and1.282751W
F9; at14.7V the documented4.044095W/1.937689W totals are unchanged. These are
model screens, not measured demand or qualified budgets. Final independent
review: scoped PASS after both corrections, no remaining material findings.
Reviewer performed no writes/hardware actions; this is not fuse, thermal,
switching, fabrication or hardware approval.

Simulation, hardware energizing/motion, procurement and fabrication: NOT RUN.
Next owner: electrical, pin-complete relay symbols then gated native integration;
exact connector mating-view numbering and K1 fab geometry remain separate holds.
