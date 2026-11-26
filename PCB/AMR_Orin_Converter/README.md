# Orin 12 V converter daughtercard

2026-10-13 packaging decision: Kartik approved integrating this converter module
and local support circuit directly into PCB-A. This standalone project is retained
as a development/test/reference design, NOT a mandatory final daughtercard.
Its J1/J2 headers and separate-board mounts are not imported into the final PCB-A
converter circuit. [Integration status](../../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
records applied source/board work; all electrical/physical holds below remain.

Editable KiCad9 engineering draft,2026-10-12. Open
[Orin_12V_Daughtercard_DRAFT.kicad_pro](Orin_12V_Daughtercard_DRAFT.kicad_pro).
The local symbol/footprint libraries use `${KIPRJMOD}` and were copied
byte-identically from the independently reviewed candidate. Future native edits
belong here; the dated evidence packet is retained, not another active design.

This supported subcard carries the TDK I1C2W010A120V-001-R, local input/output
capacitors, fitted0-ohm negative-enable link and two Phoenix power headers.
TRIM is intentionally open for nominal12V; no19V resistor or GPIO control.
Input and output returns are common/non-isolated. PCB-A's MOD2 boundary has
four power nodes; raw enable/trim stays local to this subcard.

- J1.1: fused input+ from PCB-A F6; J1.2: PACK_NEG.
- J2.1:12V output+ to PCB-A MOD2.3/Orin shunt; J2.2: PACK_NEG.
- No fuse bypass, remote compensation or alternate Orin feed is introduced.
- Input/output plugs require distinct qualified coding; no hot-plugging.

Source:10electrical components, five named nets and assigned nominal footprints.
Placement:14footprints/40pads, including four mechanical-only M3 NPTH holes,
proposed70x95mm/two-layer board. Fresh ERC0; DRC0placement violations and
0schematic-parity findings, **27unconnected**. No routing has started.
Independent bounded schematic/preview review passes; this is not fabrication
or hardware readiness.

The raw module land uses the supplied makerrev6 recommended TOP-view pattern.
The1.6mm drill/3mm pads are engineering proposals: finished-hole, solder-joint,
pin-fit, current, mounting and thermal qualification remain HOLD.
The5A/60W screen is planning, **not an output current-limiter circuit**, and does
not close the63W allocation. Exact installed-carrier allowed voltage/polarity,
attached capacitance, inrush and hot assembly ratings remain unqualified.
**Keep Orin disconnected; do not fabricate or energize this draft.**

Detailed circuit/parts/drawing evidence and exact checks:
[Orin packet](../_converter_closure_20261012/orin_daughtercard.md).
Preview: [native placement](../_converter_closure_20261012/orin-board-preview.png).
Main PCB-A and USB work: [continuation](../../docs/agentic/work/pcb-a-converter-closure-20261012.md).
