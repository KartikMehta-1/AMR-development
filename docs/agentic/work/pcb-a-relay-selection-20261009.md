# PCB-A relay and coil-driver selection task

Date: 2026-10-09. Mode: user-requested source-only component review and selection.

## Scope and ownership

Kartik accepted the next-phase plan and asked to execute it. This working session
starts with K1/K3/K5 and their coil drivers. Primary coordinator owns the report,
budget/issue-register/build-log and tracker updates. Electrical specialist
`relay_selection_lead` and independent safety specialist
`relay_selection_safety` use the documented role-contract fallback, read-only.
No purchasing, hardware operation, firmware, architecture or personal-memory
changes are authorized by this task. No recursive delegation.

Native KiCad files are read-only during candidate qualification. The physical
relay substitution is gated by exact parts/terminal maps and load/coil evidence;
external editing would additionally require closed editor/no lock and a verified
backup. Existing dirty and untracked work must be retained.

## Sources and acceptance

- Current saved project: `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/`, especially
  root and Sheets 01/03/04. Autosaves are not silently promoted.
- `PCB_CONTROL_ARCHITECTURE.md`, current build log, connector plan, power budget,
  requirements, part-selection review and layout-readiness issue register.
- Current primary manufacturer datasheets, with exact order codes and date.
- Deliver candidate comparison, coil/clamp screening calculations, protective
  path findings, conditional terminal mapping and smallest remaining gates.
- Export a fresh complete-root netlist/ERC; identify saved native bytes and
  compare electrical identity with the dated checkpoint. No claim of fresh
  whole-project visual review, simulated protection or physical qualification.

## Results

Completed: bounded first selection pass, not final qualification or native
substitution. Results in `PCB/PCB_A_RELAY_DRIVER_SELECTION.md`; current issue
register, power budget, next-phase plan, build log and project tracker updated.
Conditional K1/K3/K5 shortlist CB/CP/CPH screens at 3.683 W coils at 14.6 V
nominal resistance, or 4.079 W including ideal-clamp gate inputs before other
loads. D3 thermal solution, battery/ambient/load limits, suppression and exact
CPH Form A physical mapping remain open. No new coil rail or architecture change.

Electrical specialist inspected exact models/current manufacturer catalogs;
independent safety specialist reviewed both current source and the final report.
No material report corrections required; minor wording distinguishing K1's
main-control path from emergency NC paths applied. No specialist wrote files.

Native files were read-only; existing autosave preserved and not promoted.
Fresh saved-source component attributes and named pin/net memberships match
the dated final XML, but no old visual-byte identity is assumed. No native
KiCad note/symbol/footprint/value edit or fresh full-page visual sign-off.

### Exact checks

All commands from `D:/Kartik/Projects/AMR`, Python runtime
`C:/Users/Kartik/miniconda3/python.exe`:

- `python PCB/_relay_selection_20261009/audit_relay_selection.py`: PASS.
  Invokes `C:/Program Files/KiCad/9.0/bin/kicad-cli.exe sch export netlist
  --format kicadxml` and `sch erc --format json` on saved root, with output
  arguments under the task evidence folder. 195 components / 135 named nets /
  zero ERC; exact electrical checkpoint match and native hash stability PASS.
  Screening values generated in `audit.json`; they are not simulation results.
- `python -m py_compile PCB/_relay_selection_20261009/audit_relay_selection.py`:
  PASS.
- `python agent_harness/software/validate_harness.py`: PASS, 16 scenarios.
- `python agent_harness/software/run_static_contract_checks.py`: PASS.
- `git diff --check -- PCB/PCB_A_LAYOUT_ISSUE_REGISTER.md
  PCB/PCB_A_DEVICE_POWER_BUDGET.md PCB/PCB_A_NEXT_PHASE_PLAN.md
  PCB/PCB_A_KICAD_BUILD_LOG.md docs/project/AMR_project.md`: PASS;
  Git emitted only its ordinary CRLF normalization warning.
  Direct PowerShell line-ending whitespace scan of the new selection report,
  task packet and audit helper: PASS. Final SHA256 comparison of all 14 saved
  native files against the fresh audit: PASS after documentation updates.
- `python agent_harness/software/validate_context_memory.py`: FAIL from
  pre-existing stale stored source/role/skill snapshot hashes; not repaired in
  this task. Current source read directly rather than relying on those hashes.

Hardware, robot runtime, simulation, manufacturing and purchasing: NOT RUN.
No firmware or personal-memory/policy change, git commit or cleanup performed.
The final relay and protective-part freeze remains gated by the report's three
missing-evidence groups. Next parallel source-only priority is A04 actual module,
Orin carrier and powered-hub identity closure.

The context validator reports stale snapshots; current sources are inspected
instead. No stored context hashes or role/skill policy are rewritten.
