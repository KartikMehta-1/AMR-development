# PCB-A layout-readiness continuation evidence

Dates: 2026-10-08/09. Latest native deliverable: working PCB-A project;
`final.pdf` is its fresh eight-page schematic export. Not fabrication-ready.

## Saved work

- `baseline/`: original 14 native project files, hash-verified.
- `before-apply-20261009/`: fresh non-overwriting 14-file backup made before live edits.
- `before.xml` / PDF / ERC: original complete schematic baseline.
- `candidate*`: isolated root redraw iterations; failed candidates retained as
  evidence, never substituted for the final live project.
- `candidate-v3*`: exact electrically verified root and readable visual crops;
  independent visual PASS after 11 prior caption collisions were corrected.
- `applied-root*`: fresh working-root comparison, exact identity PASS with
  all non-root native files byte-identical.
- `final.xml`, `final-erc.json`, `final.pdf`, `final-verification.json`: final
  working project with the one intended D10 caption correction; ERC zero,
  195 component identities / 135 exact named nets and pin membership retained.
- `final-sheet06.png`, `final-d10-crop.png`: primary-reviewed final changed page
  and readable corrected caption. Root source equals the independently reviewed
  candidate. Unchanged children retain previous pass evidence in
  `../_mcp_repairs_20261008/`; no new independent all-page sign-off is claimed.
- `component-inventory.md` / JSON: generated from final XML, including exact
  net membership and DNP/exclusion fields; not an approved purchasing BOM.
- `u9-footprint-review.md`: provisional standalone exact-package footprint,
  specialist checks and fabrication/assembly gates. U9 remains unassigned.
- `browser-auth-diagnosis.md`: separate, redacted diagnosis; no login code stored.

## Exact checks and outcomes

Executed from `D:/Kartik/Projects/AMR`, using installed KiCad 9 CLI and local
Python runtimes. Output paths below are relative to this evidence directory.

```text
git status --short --untracked-files=all
  INSPECTED: existing dirty/untracked work preserved; no commit/reset/delete.
Get-Process eeschema,pcbnew + project *.lck check
  PASS before each native edit guard: editors absent, no lock.
Copy-Item explicit 14 native files + Get-FileHash comparison
  PASS: non-overwriting fresh backup, all hashes equal.
kicad-cli sch export netlist --format kicadxml -o <prefix>.xml <working-root>
kicad-cli sch erc --format json -o <prefix>-erc.json <working-root>
kicad-cli sch export pdf -o <prefix>.pdf <working-root>
  PASS for applied-root and final; ERC zero before/after.
python PCB/_layout_ready_20261008/verify_readiness.py applied-root
  PASS exact components/nets/hierarchy; all other baseline native bytes equal.
python PCB/_layout_ready_20261008/verify_readiness.py final
  PASS exact named nets and all other identities; allows exactly D10 caption
  40V -> 30V and no additional Sheet 06 edit.
python PCB/_layout_ready_20261008/prepare_root.py inventory final.xml
  PASS: 195 exported / 192 board-included / 176 board-included unassigned.
pdftoppm -f 7 -l 7 -r 150 -png -singlefile final.pdf final-sheet06
pdftoppm -f 7 -l 7 -r 200 -x 315 -y 94 -W 1500 -H 500 -png -singlefile final.pdf final-d10-crop
  PASS export; primary visual PASS for changed caption and neighbouring block.
KiCad Python pcbnew.FootprintLoad + pad number/coordinate/size assertions
  PASS specialist and primary independent checks; remains source candidate.
python agent_harness/software/validate_context_memory.py
  FAIL: known stale stored snapshots; relevant current sources inspected.
python agent_harness/software/validate_harness.py
  PASS: 16 scenarios and required definitions; no runtime/motion started.
python agent_harness/software/run_static_contract_checks.py
  PASS: namespace, e-stop docs, fault masks and skill frontmatter.
python -m py_compile PCB/_layout_ready_20261008/prepare_root.py PCB/_layout_ready_20261008/verify_readiness.py
  PASS: source-only helper syntax.
git diff --check
  PASS for tracked changes; existing LF/CRLF normalization warnings only.
```

Root patch was assembled by `prepare_root.py root-chunk N` and applied once
through apply_patch after the whole candidate passed electrical and visual
checks. An earlier intermediate wire-deletion approach was safety-rejected and
not run. No destructive staged retry or hidden connection change was used.

Final raw-file hash comparison caught a line-ending-only difference: working
root contains retained CRLF lines while the added candidate is LF. This check
initially failed, then complete normalized text AND parsed-native-object
comparison both PASS. No native object/content differs. Reviewed normalized
SHA256 is `49a71bc4fb2dc320d592cade6da59b52471b907e0ba9ba255bbe9189ac80967a`;
working raw SHA256 is
`094ef9e49b00536461eb883e8f5ecfc5925ac9a1f1d0be816321e7fcca832ab0`.
Do not claim root byte identity to the LF candidate; source/drawing identity
and net connectivity are verified independently of line endings.

Final root overview was also rendered directly from final.pdf and inspected by
primary. New-document trailing-whitespace/final-newline checks PASS. The initial
no-index diff wrapper treated its new-file difference exit status as a formatting
failure; direct line checks found no formatting defect. This did not alter files.

## Scope limits / next owner

Independent electrical and safety findings are consolidated in
`../PCB_A_LAYOUT_ISSUE_REGISTER.md`, with candidates in
`../PCB_A_PART_SELECTION_REVIEW.md` and physical brief in
`../PCB_A_PLACEMENT_CONSTRAINTS.md`. Actual relay/module/endpoint data blocks
physical footprint/outline freeze. U9 fine-pitch process/body-dimension issues
remain explicit gates, not silently accepted supplier capabilities.

No DRC on a populated board, simulation, converter/relay energizing, firmware
implementation, robot runtime/motion, purchase or manufacturing release ran.
The PCB board file is still empty; this milestone is source closure and
layout-readiness evidence, not a completed routed PCB.
