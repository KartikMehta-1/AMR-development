# PCB-A physical pin-map closure

User authorized the next step after the India component-selection pass.
Mode: source-only drawing/footprint/map work. No purchasing, supplier contact,
registration, authentication, pack probing, energized checks or robot runtime.

Primary sole writer: new drawing evidence, map register and isolated candidate
KiCad assets under `PCB/_physical_maps_20261009/`, plus canonical PCB plans/log
and project tracker. Do not change installed KiCad libraries. No active native
schematic/PCB modification until exact pin maps and closure/backup gates pass.
K5 CP alternative is not approved/adopted merely by this continuation.

Relay specialist: read-only exact CP/CPH Form-A geometry and terminal evidence.
Independent reviewer: read-only pad/net/orientation and scope checks on result.
No recursive delegation or concurrent shared writes.

Baseline: `_india_parts_20261009/audit.json`,195 components/135 nets/ERC0;
verify current native hashes before using it. Preserve P4 allocations and all
power behavior, including automatic emergency power return but fresh UI motion
permission. Proposed connector families/parts remain conditional on actual
wire/contact/thermal/low-level duty and full harness sourcing.

Completion: primary drawing identities and views, explicit exact/held geometry,
logical-to-physical pin tables, candidate footprint checks/preview when supported,
unchanged active-source audit and focused independent review. A held manufacturer
drawing remains held; no guessed physical pin mapping or fabrication approval.

## Result and evidence

Completed nominal K1/CP/CPH Form-A terminal-map closure, not physical release.
See `PCB/PCB_A_PHYSICAL_PIN_MAPS.md`. Saved exact public ACP331/ACPP341 CAD,
rendered and visually checked4/5legs. Correct K1 coilcolumn9.5mm established.
Two isolated CP/CPH footprint candidates use explicit mirrored top-view mapping
and project IDs; K5 duplicateNO pads both4. Neither is assigned to livePCB-A.
Native replacement remains pending backup/editor gates and part decisions.

Connector identities researched: correct J9 peg A2 not flange A1; sequential
library rows not proof of manufacturer/cable cavity numbering. Manufacturer
drawings identified; local normal downloads timed out and web screenshots did
not deliver inspectable pixels. Connector physical adoption remains HOLD.
K1 rectangular-hole fabrication, K5 sourcing, current/suppression/thermal/load
qualification remain HOLD. No K5 alternative adopted. No hardware/purchase/auth.

### Exact source-only checks

- `C:/Users/Kartik/miniconda3/python.exe PCB/_physical_maps_20261009/audit_sources.py`:
  PASS; fresh netlist/ERC,195components/135nets/0violations,14native hashes and
  exact component/net graph unchanged versus `_india_parts_20261009/`.
- `C:/Users/Kartik/miniconda3/python.exe PCB/_physical_maps_20261009/build_candidates.py`:
  PASS isolated generation; proposed copper/courtyard NOT rating-qualified.
- `C:/Program Files/KiCad/9.0/bin/python.exe PCB/_physical_maps_20261009/check_candidates.py`:
  PASS KiCad9.0.6 parse and all candidate pad positions/drills/IDs.
- `C:/Users/Kartik/miniconda3/python.exe PCB/_physical_maps_20261009/render_relay_dxf.py`:
  Initial FAIL on unsupported INSERT. Fixed by explicit proof of empty identity
  PP1 block; final PASS all source geometry. Raw title text retained in JSON;
  display normalizes full-width Latin characters for available font.
- `C:/Users/Kartik/miniconda3/python.exe PCB/_physical_maps_20261009/preview_candidates.py`:
  PASS diagnostic view; revised label/footer spacing visually inspected.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/validate_harness.py`:
  PASS16scenarios.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/run_static_contract_checks.py`:
  PASS source topic/e-stop/fault/skill contracts.
- `C:/Users/Kartik/miniconda3/python.exe agent_harness/software/validate_context_memory.py`:
  FAIL existing stale snapshot hashes, plus changed canonical progressdocs;
  current touched sources inspected, no blind hash refresh.
- `git diff --check`: PASS with existing LF/CRLF warnings; untrackednewfiles
  are separately syntax/parser checked. Existing dirty work preserved.
- Simulation/hardware: NOT RUN. Native symbol replacement/footprint assignment:
  NOT DONE. PCB fabrication/routing readiness: NOT ESTABLISHED.

Independent review found an initial P1 candidate error: K5 vertical contact slots
incorrectly reused CP2.0mm length. Root verified the CPH maker drawing and
corrected both COM/NO to2.5mm (0.9wide), enlarged proposed copper to1.9x3.5mm,
regenerated candidates and reran parser/preview. Final independent bounded
re-review: PASS after correction, no remaining material finding within scope.
Reviewer checked actual footprints/map/check/preview, view transform, leg counts,
pad/net identities, K1 coilcolumn and all14unchanged native hashes. Fabrication,
K1 openings, sample fit/revision, sourcing and connector numbering remain HOLD.
No agent agreement is manufacturing/hardware approval. Primary remains sole writer.
