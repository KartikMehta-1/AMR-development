# USB protection margins and passive closure

2026-10-13. User requested continued source-only PCB development. No purchase,
fabrication release, runtime/firmware/hardware operation. Preserve all dirty work.
Editors/locks checked absent. Prior native checkpoint is unchanged at start.

Primary owns native candidates, helpers and canonical progress docs. Reused
electrical lead `pcb_electrical_review` owns ONLY
`PCB/_usb_margin_20261013/protection_revision.md` and `protection_calc.py`.
Reviewer is read-only; workers do not delegate or alter shared/native files.

USB boardSHA76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820;
schematic2b6b3e13c12718804d89445988ea15d306435d57d846427d2b2da69a8156bc07.
Main boardSHA910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4;
Sheet06SHA87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab.
Prior checker/independent review: USB17electrical/21footprints/70pads/12nets;
ERC0/DRC0geometry/0parity/50unconnected, no routing. OV candidate11new physical
parts +7excluded existing context, ERC0/source/readability PASS, not integrated.

## Bounded objectives

1. Lead closes or concretely redesigns narrow static/reset/EN margins using
   manufacturer guaranteed limits, not typical leakage as maximum. One recommended
   source topology/value set and interval reproduction; honest remaining dynamic,
   brownout/ground/aging/hardware holds. Keep normally ON, service OFF, return ON
   after STM reset; no motion/emergency architecture change.
2. Primary selects exact missing converter passives and records original-versus-
   new metadata identities. No invented unavailable2.21M precision0805 part;
   OV values/package plan may change only after complete review.
3. Native candidate edits only with verified backup, exact intended graph/part
   delta, fresh ERC/render and board parity. Main R45 unchanged until complete
   monitor integration review. No bare MCU/H-bridge or fuse/current increase.
4. Focused independent review of changed margins/candidate source, then current
   canonical checkpoint and smallest next owner/action.

Context validator FAIL for existing stale snapshots; relevant current sources
and instructions inspected. No snapshot rebaseline/personal-memory/skill edits.

## Completed source checkpoint and review status

Ruling: keep the existing dirty workspace and dated evidence in place; no
worktree move, commits or scratch cleanup. This is the user's existing native
PCB workflow, not a new software feature branch. Reverting or relocating it
would risk unrelated user work. The continuation only reran existing checks and
completed review/progress documents; no new production code was added.

1. **Passive identity task COMPLETE at source-selection level.** Converter
   C8=GRM21BR71H104KA01L, C9=C0805C220J5GACTU,
   R4=CRCW080515K8FKEA and R5=CRCW0805100RFKEA. Twelve hidden metadata fields
   changed under verified backup; all values, graph, footprints and UUIDs
   preserved. All 17 electrical references have selected MPNs. The converter
   board remains byte-identical and unrouted. C8 lifecycle/stock is still open;
   an indexed manufacturer warning is not live exact-suffix confirmation.
2. **Replacement control proposal IMPLEMENTED, full protection closure OPEN.**
   Lead report and deterministic calculation frozen; isolated editable RevB
   schematic uses REF5025EIDR, TLV1812DR and SN74LVC1G97DBVR configured as AND.
   23 physical parts plus two excluded existing endpoint contexts; 21 nets.
   Outputs are separate, feedback is before R15 and R16=33 kΩ. No additional
   main-board circuit, connector pin or motion interface is implemented.
   Conditional reset margin is 16.492 mV. EN HIGH minimum 2.39045 V / LOW maximum
   0.09972 V. Exactly-zero logic VCC screen gives EN<=0.33997 V, **not** general
   power-loss or partially powered startup closure.
3. **Native electrical/source and primary visual gates PASS for the detail.**
   Fresh native XML/ERC/SVG match the saved source; ERC zero, exact graph/value/
   pin/package assertions pass. Primary inspected full-page and functional close
   views. Raw-input power flag and existing drawing repairs were rechecked.
   All held accuracy/POR/backfeed/dynamic/physical claims remain explicit.
4. **Independent review PARTIAL, RevB review PENDING.** Earlier reviewer
   converter metadata/source/changed-page readability PASS is valid for that
   unchanged source hash. The subsequent independent RevB review stopped with
   an out-of-credits error before delivering a result. No review PASS is inferred
   from the dispatch. [Primary author's review](../../../PCB/_usb_margin_20261013/primary-review.md)
   records the separate self-review and integration holds. Do not repeat the
   earlier converter review just to compensate for the missing RevB review.
5. **Canonical docs aligned.** Build log, layout issue register, converter/RevB
   READMEs, power budget, connector plan and project tracker distinguish the
   current RevB proposal from historical wired-OR work. Main R45 is still
   33.2 kΩ. Routing preparation is recorded; no tracks/vias/zones were added.

## Frozen saved identities

| Source | SHA256 |
| --- | --- |
| Current USB converter schematic | fe82127a576651422ba617b88571c74552594e8d042235eef44fa5a0531c3862 |
| Unchanged USB converter PCB | 76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820 |
| Isolated RevB schematic | f471189b4c27d7dc859cab7d7a87b54608ce9442cd3213a9e8f4f87256c3c711 |
| RevB local symbol library | bc4dbf416594af69d8aafb94c2b7589c0050210f0822756dc3ca2f5d4c3c556c |
| Lead calculation helper | e7e819ccd499f38cd732ffa2778a01fca51acb65b277e6fdcacb7e1d652db1bc |
| Lead report | ea5f7b28a6f92e5b32a36a8d2338539c5cbe384e6ed8eda58eebc06c5edccb39 |
| Unchanged main PCB-A Sheet06 | 87f87d92154f9e61239a35cbc72a7d8cc2c73b80f0309b2d4a34a69c4012a3ab |
| Unchanged main PCB-A PCB | 910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4 |
| Unchanged Orin converter PCB | 25d646f55f4b71f16806ff22eef35b88dc5eaa386084111568bde67e121cbeb9 |

## Fresh checks on resumed continuation

From `D:/Kartik/Projects/AMR`, KiCad CLI9.0.6 and Miniconda Python were used:

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml --output 'PCB/_usb_margin_20261013/protection-revb.xml' 'PCB/_usb_margin_20261013/OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json --output 'PCB/_usb_margin_20261013/protection-revb-erc.json' 'PCB/_usb_margin_20261013/OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export svg --output 'PCB/_usb_margin_20261013/protection-revb-svg/' 'PCB/_usb_margin_20261013/OV_Revision_B/PCB_A_USB_Protection_RevB_DRAFT.kicad_sch'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_margin_20261013/render_protection_revb.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_margin_20261013/verify_protection_revb.py'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml --output 'PCB/_usb_margin_20261013/usb-converter.xml' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json --output 'PCB/_usb_margin_20261013/usb-converter-erc.json' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' pcb drc --format json --schematic-parity --output 'PCB/_usb_margin_20261013/usb-board-drc.json' 'PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pcb'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_margin_20261013/verify_converter_metadata.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'PCB/_usb_margin_20261013/protection_calc.py'
& 'C:/Users/Kartik/miniconda3/python.exe' 'agent_harness/software/validate_context_memory.py'
```

All native export/helper commands exit0. RevB ERC0; converter ERC0,
DRC0 geometry/0parity/**50 unconnected**. Fresh helper JSON compared equal to
the saved calculation and RevB source-check JSON. Optional KiCad Documents and
registry setup writes printed sandbox-denied messages; the actual reports and
plots completed and were read. No host configuration was changed.
Context-memory validation exits1: existing stale source snapshots; current
task sources were inspected and snapshots were not blindly rebaselined.
No whole-project software suite, simulation, firmware/runtime, electrical
energizing, robot action, procurement or fabrication release was performed.

## Next owner and bounded work

Electrical owner: resolve reference-ramp/partial-brownout behavior and the
remaining comparator/Schmitt/reference-load accuracy budget before main-board
integration. Powered-off input/backfeed and dynamic turn-off qualification
must be explicit. Primary can verify an active C8 alternate without a new
user choice; preserve the dated selection evidence and native identity chain.
Independent reviewer: resume ONE RevB review against the frozen source/report/
helper hashes when available. Main integration must replace/reallocate the
old Q6/control parts, not install both controls together, then rerun root/child
netlist, ERC, native PCB parity and changed-sheet visual checks. Routing follows
local placement/current/thermal/process work, not this source-only pass.
No additional user input is needed for this recorded checkpoint.
