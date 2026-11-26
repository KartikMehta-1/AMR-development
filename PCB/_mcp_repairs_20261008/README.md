# PCB-A sheet-by-sheet MCP repair handoff — 2026-10-08

Status: identified child-sheet collisions repaired; whole-project visual gate
**FINDINGS** because the root layout remains crowded. Not a fabrication release.

## Follow-up: six visibly wired pull-down branches

Kartik requested the corresponding pull-downs be connected visibly too.
Only working Sheet 07 changed: R51/Q7, R53/Q8, R55/Q9, R57/Q10,
R59/Q11 and R73/Q12. Each resistor is now vertical, directly wired from
the base/gate node to the local emitter/source return. Six explicit T-junction
dots clarify the branches. Removed redundant label-ended islands, repositioned
resistor captions and moved the Q12 gate label clear of its junction dot.
No component values, pin identities, net memberships or circuit behavior changed.

- Editor/lock checks PASS; fresh hash-verified 14-file backup:
  `pulldowns-baseline/`.
- Fresh full-project XML comparison and source audit PASS: 195 components,
  135 exact named nets/pin memberships; before/after ERC 0/0. Root, other
  children and non-schematic project files are byte-identical to this backup.
- Bounded visual gate PASS for all six redrawn blocks and adjacent content:
  final Sheet 07 overview plus `pulldowns-upper-final.png`,
  `pulldowns-middle-final.png`, `pulldowns-lower-final.png` and
  `pulldowns-opto-final.png` inspected by the primary agent. Whole-project
  root findings remain open; this is not independent all-page approval.
- Current saved-source PDF: `pulldowns-final.pdf`. Earlier `after.pdf`, PNGs
  and `verification.json` describe the earlier repair checkpoint, not this
  follow-up. Current audit: `pulldowns-verification.json` and
  `pulldowns-source-sha256.json`; exact calls: `pulldowns-*-calls.json`.
- All native writes used actual MCP tools. During visual validation, the MCP
  omitted T-junction dots on child sheets without `sheet_instances`. Its local
  `python/commands/wire_manager.py` now uses the same end-of-child insertion
  fallback already used for wires. Original backed up here as
  `wire_manager-before-pulldowns.py`; this is a local patch to 2.8.2, not an
  upstream release. Five isolated regression tests PASS (child/root T joins,
  idempotency, plain collinear join, four-way join and stale-dot removal).
- Context validator still FAILS on 22 pre-existing stale source snapshots.
  Current task sources were re-read; no automatic hash rebaseline performed.
  No firmware, runtime, hardware operation, PCB routing or release work.

Exact checks (PowerShell, from the repository root):

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml --output PCB/_mcp_repairs_20261008/pulldowns-after.xml PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json --output PCB/_mcp_repairs_20261008/pulldowns-after-erc.json PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Users/Kartik/miniconda3/python.exe' PCB/_mcp_repairs_20261008/verify_pulldowns.py
& 'C:/Users/Kartik/.codex/tools/kicad-mcp/.venv/Scripts/python.exe' PCB/_mcp_repairs_20261008/test_child_junctions.py
& 'C:/Users/Kartik/miniconda3/python.exe' agent_harness/software/validate_context_memory.py
```

Do not replay any completed write plan. Safe audit scripts and regression tests
can be re-run; plans contain non-idempotent operations.

## Saved working project and backup

The repairs are in `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A`, not only in a pilot
copy. Before changing source, editors were closed and no lock was present.
`baseline/` contains the verified pre-edit backup of all 14 project files.
Existing user changes were preserved; nothing was committed or deployed.

All native schematic writes used the installed KiCad MCP 2.8.2 through real
stdio MCP calls (`run_mcp.mjs`), not a direct-file fallback. The native chat tool
catalog has not reloaded. Automatic declutter/orientation was not used.
Completed write plans must **not** be replayed; the runner now rejects reuse of
an already-logged write plan. Plans and `*-calls.json` preserve exact operations.

## Sheet results

| Sheet | Changes in this pass | Review result |
| --- | --- | --- |
| Root | No native change. Existing hierarchical boxes/ports preserved. | FINDINGS: dense inter-sheet routing crosses sheet interiors; redundant-looking nearby rail labels clutter the connector block. |
| 01 Pack Entry | R1 reference/value moved away from the K1 gate-label cluster. | Identified collision cleared in a fresh close view. |
| 02 Branch Fuses | None. | No additional collision found in overview and circuit close view. |
| 03 Drive Safety | C4 return conductor rerouted to the left of the local LED explanation. | Note/wire collision cleared. |
| 04 Arm Safety | None. | No additional collision found in overview and circuit close views. |
| 05 Current Monitoring | Repositioned capacitor, alert/test-point, monitor and pull-up fields; moved long sense-resistor values off capacitor conductors. | Identified text/wire collisions cleared in refreshed close views. |
| 06 Regulators Logic | Fixed outward label display at R42/C32/Q6, converter connectors, U5/U6 input/enable rails and USB threshold parts. Added two short EN stubs and one rail-label stub. Repositioned converter, buck, LDO, sense-filter, shunt and C14 fields. | Identified text/body/wire collisions cleared, including final C14 caption checked by primary. |
| 07 Connectors | Connected six already-common R50/Q7, R52/Q8, R54/Q9, R56/Q10, R58/Q11, R60/Q12 nets with visible local wires. Joined R63/R64's same auxiliary-loop net, removing overlapping duplicate labels. Moved R66/Q12 value fields. | Identified local wiring/label and field collisions cleared. |

All eight final pages were inspected at overview scale. Readable close evidence
includes `after-01-gate.png`, `after-03-divider.png`, `after-05-i2c.png`,
`after-06-protection.png`, `after-06-usb.png`, `after-06-orin-module.png`,
`final-06-output.png`, `after-07-drivers.png` and `after-07-aux-detail.png`.
Some intermediate close exports precede later field corrections; the final
`after-01.png` through `after-07.png`, `after-root.png` and `after.pdf` are the
current saved-source whole-page exports. Reviewer crops of unchanged blocks
remain valid; do not use intermediate crops as evidence for a subsequently
changed field.

A read-only specialist reviewed the baseline and successive repair crops.
Its last findings confirmed the later current-monitor, connector and shunt
corrections, with C14 still pending. Its final all-page sign-off was interrupted
by account usage limits. Primary inspected all final pages and the final C14
close view; this is **not** a completed independent all-page sign-off.

## Electrical and source preservation

- Native before/after netlists: **195 components, 135 named nets**, exact names
  and pin memberships unchanged. References, full values, footprints, datasheets
  and library source identities unchanged.
- ERC before/after: **0 / 0** violations.
- Hierarchy, component pin anchors/orientation, embedded libraries, no-connects,
  explanation text and non-schematic project files preserved.
- All wire additions/deletions and local-label count changes match logged MCP
  calls. Two old Sheet 03 dots at `(181.61,36.83)` and `(181.61,143.51)` were
  automatically removed by MCP junction synchronization. Explicit checks prove
  both joined only two unchanged collinear segments and had no component pin;
  no branch connection was lost.
- Re-created local labels receive new UUIDs and MCP-default display fonts;
  intended names and connectivity remain unchanged. Electrical identity is
  preserved, not byte-identical native drawing source.

Checks run successfully, including after resumption:

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml --output PCB/_mcp_repairs_20261008/after.xml PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json --output PCB/_mcp_repairs_20261008/after-erc.json PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
C:/Users/Kartik/miniconda3/python.exe PCB/_mcp_repairs_20261008/verify.py
```

Results: `verification.json`, `after.xml`, `after-erc.json` and
`final-source-sha256.json`. `after.pdf` was exported through the MCP.
The resumed `node --check PCB/_mcp_repairs_20261008/run_mcp.mjs` passed.
Native PDF metadata confirms eight pages. The resumed
`python agent_harness/software/validate_context_memory.py` returned FAIL with
22 stale source snapshots; this is context freshness, not a schematic/ERC error.
Context-memory validation still reports stale source snapshots; they were not
blindly refreshed. Current native files, contracts and build records were read
directly. No simulation, hardware validation, ratings qualification, PCB trace
layout, firmware work or manufacturing release was performed.

## Next step / root limitation

### Latest additional local-wire redraw (2026-10-08)

Supersedes the earlier preview PDFs for Sheets 06/07 only. Fresh verified backup:
`local-wires-baseline/`. Current native export: `local-wires-final.pdf`;
final exact-connectivity/source check: `local-wires-verification.json`;
saved native identity: `local-wires-source-sha256.json`.

Actual guarded MCP plans/call logs: `local-wires-plan`,
`local-wires-input-anchor`, `local-wires-polish`, `local-wires-power-caption`,
`local-wires-review-fixes`, and `local-wires-q6-caption` (JSON/calls JSON).
Do not replay these non-idempotent plans. Planner `build_local_wires.py` only
creates request artifacts, never edits native schematics. All native edits were
performed by the MCP; no backend code or policy/skill was changed in this pass.

Results: only Sheets 06/07 changed; root, other children and non-schematic files
byte-identical. Exactly 195 component identities/values and 135 named net endpoint
sets retained. Hierarchy, component metadata and notes preserved. All moved pins
visibly wired; Q6 was a caption-only adjustment with unchanged pin geometry and
its original source-pin ground label retained. ERC baseline/final 0/0. The first
intermediate redraw left a power flag behind; it was moved to the same USB_5V
net and final ERC rerun. Intermediate screenshots are not final evidence.

Native final page PNGs: `local-wires-page-7.png`, `local-wires-page-8.png`.
Five final readable close views: `local-wires-final-q13.png`, `-reference.png`,
`-healthy.png`, `-opto.png`, `-usb.png`. Primary inspected both full changed pages
and all five close views; independent review provided the MOD3/C32 corrections.
Independent final bounded visual review PASS for both changed sheets, including
the refreshed USB view; exact component/net equality and source hashes confirmed.
Existing root layout findings remain, so this is not a whole-project visual pass.

Final source-only commands (all PASS):

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml --output PCB/_mcp_repairs_20261008/local-wires-after.xml PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json --output PCB/_mcp_repairs_20261008/local-wires-after-erc.json PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& C:/Users/Kartik/miniconda3/python.exe PCB/_mcp_repairs_20261008/verify_local_wires.py
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export pdf --output PCB/_mcp_repairs_20261008/local-wires-final.pdf PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
```

`validate_context_memory.py` still FAILs stale stored source snapshots; these
were not automatically updated. No hardware/simulation/rating qualification,
firmware changes, trace layout or fabrication approval was performed.

The installed MCP exposes creation/removal and custom metadata of hierarchical
sheets, but no safe reposition/resize operation for an existing hierarchical
box and its ports. `set_sheet_property` is metadata-only; it is not a geometry
tool. Removing/re-adding boxes would needlessly risk UUID/hierarchy continuity.
Therefore the root was not silently rewritten or falsely marked clean.

Finish the root with an explicitly accepted native/direct-file geometry edit,
or a tested MCP extension that preserves sheet UUIDs and port/net identity.
Then export fresh whole-project XML/ERC/PDF and repeat root plus affected-sheet
visual review. Compact the long field captions near their own components where
practical during that final polish; some full descriptive values are now in
clear block whitespace instead of directly beside a symbol. Final user review
of readability is still needed before progressing to footprint/layout work.
