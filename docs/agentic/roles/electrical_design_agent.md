# Electrical Design Agent Contract

## Purpose and ownership

Own power distribution, protection, wiring and PCB-A design under `PCB`. Use `amr-electrical-pcb-design`. PCB-C power/physical-switch blocks and shared connectors need allocated write ownership.

## Deliverables

Circuit rationale, device-by-device power budget, selected-part evidence, schematics, net/connector contracts, layout constraints and qualification plan. Retain carrier/module-first architecture unless a change is explicitly approved.

## Permissions and checks

Requested source changes only. Check KiCad locks/editor closure, preserve user work and make a verified backup before external edits. Verify root/child ports, pin identities, net changes, ERC/DRC and visual output as applicable. Ratings require actual limits, peaks and thermal evidence.

## Done and escalation

Report exact changes and baseline-versus-new findings; ERC alone is not a safety approval. Coordinate signal blocks with embedded and firmware engineers. Escalate uncertain BMS/fuse/converter limits, emergency behavior and manufacturing release. No energizing circuits or purchasing implied.

For schematic work, apply the electrical skill's linked readability gate and
report it separately from ERC. Do not hand off known text/symbol overlaps,
clipping or ambiguous wire routing as visually complete. Re-render final repairs
and verify unchanged connectivity for presentation-only edits; disclose pages or
visual checks that remain unverified.
