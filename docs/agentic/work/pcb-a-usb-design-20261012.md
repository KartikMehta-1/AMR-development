# PCB-A USB converter/protection candidate implementation

2026-10-12. User requested continued PCB development. Source-only design,
research, native candidates, validation and relevant progress docs are in scope;
no purchase, fabrication release, firmware/runtime, energizing or physical test.

## Ownership and baseline

Primary is sole native/shared writer. Electrical lead (`pcb_electrical_review`,
reused with a new bounded assignment) owns only Q6 selection/report/math in new
`PCB/_usb_design_20261012/`. Independent reviewer `component_closure_review`
is read-only after concrete candidate sources exist. Workers do not delegate;
existing dirty CAD/agent/code/docs are preserved. No personal-memory/skill edits.

Main board SHA910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4;
Sheet06 SHA87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab.
194components/135nets/190footprints/600pads; ERC0, DRC0placement/439unrouted/
4intentional-DNP parity. Orin standalone draft already checked, not reopened.
No editor process or lock found at start. Context snapshot FAIL is existing
stale-source warning; relevant current sources/role/skills refreshed, not rebased.

## Planned source deliverables

1. Exact Q6 G1/S2/D3 SOT23 selection with maker hot leakage and low-current
   3.3V drive evidence, including existing R47/R48 gate divider.
2. Reproducible2.21M primary-OV interval model including previously excluded
   Q6 drain leakage; preserve remaining honest dynamic/aging/ground holds.
3. Actual standalone TPSM63610RDFR USB daughtercard and independent OV candidate
   using the prior fixed proposal, verified exact symbol/pad maps and defaults.
4. Fresh net/ERC/native images and independent source/readability review.
   Any PCB-A protection integration requires verified backup and review of the
   COMPLETE monitor before backup R45 changes. R45 remains33.2k until then.

Normally ON / service-OFF / ON after STM reset contract stays unchanged. UI
motion permission and hardwired emergency cuts are out of this circuit change.
No extra MOD3 signal/power bypass, no instantaneous5.25V clamp or guaranteed
6Acontinuous/current ceiling;8A converter reserve is separate. Physical hub/
carrier/current/thermal/routing/coding/process remain later qualification gates.

Detailed prior proposal: `PCB/_converter_closure_20261012/usb_coordination.md`.
Primary will record implemented versus proposed files, checks, actual open
findings and next owner here after review.

## Completed source checkpoint —2026-10-13

Implemented native artifacts (root sole writer):

- `PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pro/.kicad_sch/.kicad_pcb`,
  portable local libraries/tables and README.17electrical components/12nets,
  21footprints/70pads =62numbered electrical+8NPTH; four board-only M3 mounts.
  Proposed70x95mm/four copper layers; ZERO tracks/vias/zones. Raw22pad land
  and12rounded paste windows derive from actual maker PDF;81.83864% nominal
  coverage is a process proposal, not approval.
- `PCB/_usb_design_20261012/OV_Candidate/` explanatory native one-sheet project:
  18graph components/15nets,11new physical parts +7existing context symbols
  excluded from board/BOM. Proposed U14/U15,R72–R77,C37–C39 future main mapping.
  No separate PCB, no actual PCB-A integration. Main R45 remains33.2k.
- Lead Q6 report/helper and reproduced JSON in this audit folder. Proposed
  BSS138BK,215 G1/S2/D3 with330ohm/10k1% gate network, not applied to main.
  Static screen includes0..10uA hot VGS0 drain leakage. Rising5.197271–5.240064V,
  reset margin7.321mV and releasedEN margin21.463mV are CONDITIONAL results,
  not complete catalog guarantees. Comparator HiZ0.1nA is TYP/not max; hot
  nonzero-gate/leakage/sink, reset/brownout, dynamics/aging/ground remain open.

### Repair and identity evidence

Verified native backups:
`backup-before-bus-normalization/`, `backup-before-ov-field-repair/`,
`backup-before-usb-placement-repair/`, `backup-before-usb-edge-margin-repair/`.
All relevant copies were SHA-compared before their native repair.

Initial converter ERC45 traced to unsplit authored wires at branch points;
explicit segmentation, repeated-output pin typing and an unused tail cleanup
gave ERC0. Independent source and fresh native schematic overview/close views
PASS. OV ERC0 already; three rotated resistor fields and R6 value placement
repaired without graph changes; final native overview/close views PASS.

USB board initial8placement findings (3clearances,4courtyards,1clipped silk)
were repaired by C2/C4−0.7mm and C3/C5+0.7mm. One resulting reference overlap
was repaired by moving R4's field. After independent review, J1/J2 were moved
+2mm in X to give edge margin. The temporary J1-only move created a courtyard
overlap; the complete two-header move resolved it. Final DRC0, no waivers or
exclusions. Independent final reviewer reports nominal J1left courtyard margin
1.515mm, J2right1.895mm and inter-header gap1.410mm; fit/tolerance still HOLD.

Final sourceSHA:

| Source | SHA256 |
| --- | --- |
| USB schematic |2b6b3e13c12718804d89445988ea15d306435d57d846427d2b2da69a8156bc07 |
| USB raw land |2c05b003169d8f8267cabc898fc02c4cdcf39eb48403cb0d6865f0c11b5fe7bf |
| USB final board |76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820 |
| OV schematic |4cb37f2bfa8965ea894f7c62bdab67c3c97ffd12b0246858f826d32f5cb350f7 |

Main board/Sheet06 baseline hashes above and reviewed Orin board
25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9
remain unchanged. Current-source checker enforces them; no USB candidate parts
were added to PCB-A's counts or panel/root allocations.

### Exact software-only checks

Run from repository root with KiCad9.0.6 CLI:

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml -o 'PCB/_usb_design_20261012/usb-converter.xml' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json -o 'PCB/_usb_design_20261012/usb-converter-erc.json' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml -o 'PCB/_usb_design_20261012/ov-candidate.xml' 'PCB/_usb_design_20261012/OV_Candidate/PCB_A_USB_OV_Candidate.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json -o 'PCB/_usb_design_20261012/ov-candidate-erc.json' 'PCB/_usb_design_20261012/OV_Candidate/PCB_A_USB_OV_Candidate.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' pcb drc --format json --schematic-parity -o 'PCB/_usb_design_20261012/usb-board-drc.json' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pcb'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' pcb export svg --mode-single --layers F.Cu,F.Silkscreen,Edge.Cuts,Dwgs.User --page-size-mode 2 --exclude-drawing-sheet -o 'PCB/_usb_design_20261012/usb-board.svg' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pcb'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_design_20261012/render_usb_board.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_design_20261012/verify_usb_sources.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_design_20261012/q6_monitor_calc.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'agent_harness/software/validate_context_memory.py'
```

- Fresh converter/OV exports and ERC PASS0. Final board geometry/parity PASS0;
  **50unconnected**, expected but still not routing-complete.
- Source checker PASS: exact complete USB net membership, OV critical nets/
  population exclusion, all board nets/paths, maker pads/paste, allowed placement
  delta, four-layer outline, no routing/waivers, unchanged baseline hashes and
  helper AST syntax. Saved `source-checks.json` and `q6-monitor-results.json`.
- Lead Q6 assertions and independent reproduction PASS. Prior independent
  converter/OV source and final full-sheet/close-view readability PASS reused
  against unchanged sourceSHAs, not repeated as another circuit-design task.
- Independent `usb_board_review` final source gate PASS and bounded board-preview
  gate PASS against current finalSHA; no native writes. Native load, padnet,
  exact land, backup identity, bounds and fresh images independently inspected.
- Context validator FAIL for existing stale source snapshots. Relevant instructions
  and live task sources refreshed; no automatic hash rebaseline/context/skill edits.
- Sandbox denied KiCad optional per-user Documents/registry configuration writes;
  actual fresh exports/reports and native loads succeeded. No global settings changed.
- Simulation, firmware changes, runtime, physical testing, fabrication: NOT RUN /
  NOT AUTHORIZED by this source phase. No electrical-current or safety certification.

Canonical progress/build/issue/component/budget/connector/project docs updated;
duplicate generated Orin checkpoint blocks in build/layout logs removed after
exact content comparison. No user-specific prose was discarded.

## Next owner and remaining work

Electrical/root: close guaranteed comparator/MCU-Q6 reset and hot bounds, or
revise the candidate to create defensible margin. Exact passive MPNs and assembled
output capacitance/current/thermal budget remain to select/qualify. Then integrate
the COMPLETE primary monitor under verified backup with existing R44/R47/R48
pad orientation preserved; review changed nets/root/ERC/images/parity BEFORE
changing backup R45. No extra panel/MOD3 interface has been requested.

Advance routing/layout and supported converter/harness assemblies after circuit
review: local hot-loop/bypass/FB paths, copper/ground planes, thermal-via/stencil
process, contact coding, mechanical fit and fault/current/temperature qualification.
Retained XL4016 supported adapter is still open. Main high-current staging is not
a routing-optimized placement. Physical hub/carrier limits and battery/BMS bounds
must be confirmed before operation or rating freeze. No immediate user choice is
needed for the next safe source-design work; hardware approval remains separate.
