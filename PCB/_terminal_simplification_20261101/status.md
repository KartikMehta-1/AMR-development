# PCB-A terminal simplification — 2026-11-01

Current checkpoint: the earlier J2/J6/MOD1 transfer is confirmed in the user-saved PCB. Subsequent J3/J4 common-terminal and F5/K5 migration is also complete and verified. Use [completed current status](../_connector_arm_standardization_20261101/status.md) for the saved-board checks and remaining placement work. Earlier pending statements below describe the initial interrupted stage.

- J2: Wurth 691218410002 fixed 2-way terminal, 7.62 mm pitch, 30 A catalog class.
- J6: Wurth 691137710002 fixed 2-way terminal, 5.00 mm pitch, 16 A cULus / 24 A VDE.
- MOD1: TWO 691137710002 blocks, four existing logical pins. Its BOM field `Terminal Block Quantity=2` must multiply the single schematic-row quantity. No separate mating plugs. This is not the REES52 module's mechanical footprint; support above PCB-A and exact mounting holes remain pending.
- F1 and J1/J3/J4/J8/J9/J10 retained, including existing battery, arm, Orin and hardwired safety interfaces. No protection limit/fuse setting or net topology changed.
- Updated all affected MPN/manufacturer/datasheet/assembly fields and three Sheet06 notes, including an obsolete Orin boost-description note that contradicted the already implemented direct battery feed.

Evidence: 65-file hash-verified backup; baseline/canonical ERC 0 errors / 0 warnings; `canonical-graph-verification.json` PASS: 223 parts, 149 nets, every pin/net membership and source symbol/hierarchy identity preserved. New footprint artwork created through Konnect, queried back, and plotted on `land-check/Terminal_Land_Check.kicad_pcb`; drawing provenance and selection review are in `selection-review.md`. Scratch offline pad reader failed to identify legacy `fp_text` references, so its not-found results are NOT successful pad verification; library query/read-only native snapshot and native plot provide the actual evidence.

Canonical board still has 223 footprints and original SHA256 03a684642e35616a4600c1dea4e61fc23c63238312f1b4aea1aa4e27d1658d4e. Saved pre-transfer DRC: 511 errors / 153 warnings, 158 geometry findings, 495 unconnected entries and 11 parity warnings (four legacy plus seven from this pending transfer). No tracks/vias added.

New exact terminal footprints intentionally have no 3D associations; old Phoenix/Molex models must not be carried onto replacement parts. Native PCB transfer, placement/access, hot-current/fault/strain/vibration validation and new 3D assets remain separate tasks. No fabrication, ordering or hardware energizing approval.
# Superseded transfer checkpoint

J2/J6/MOD1 transfer is confirmed present in the 2026-11-01 user-saved baseline.
The subsequent J3/J4 common-terminal and F5/K5 migration is now complete and
verified. Use [current completed status](../_connector_arm_standardization_20261101/status.md)
for actual saved-board state; pending-transfer statements below are historical.

