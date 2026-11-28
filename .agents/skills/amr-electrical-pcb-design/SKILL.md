---
name: amr-electrical-pcb-design
description: "Design or review AMR KiCad power, protection, MCU/sensor interfaces and connector circuits, including schematic readability, with backup, netlist and rating-evidence checks."
---

# AMR Electrical PCB Design

Read the electrical or embedded hardware role under `docs/agentic/roles/` as appropriate. Read current PCB build log, control architecture, connector plan and touched schematic/library files; older checkpoints are not current evidence.

Preserve carrier/module-first design unless an integration change is approved. Allocate one writer per shared schematic/interface. External KiCad editing requires closed editor/no lock and a verified backup; do not bypass an active lock.

Check exact selected device/package datasheet and symbol-to-footprint pin mapping. Reason through polarity, common return, signal voltage, reset/disconnection defaults, protective current path and thermal/inrush conditions. Keep ratings and measurements provisional until supported.

For source edits, compare before/after connectivity and component identity, root/child hierarchical ports and orphan cables. Export netlist, ERC and visual schematic when tools exist; report old versus new findings. Layout changes additionally need DRC, current/thermal path, clearances and connector/mechanical review.

## Schematic readability gate

For schematic creation, edits or review, read [references/schematic-readability.md](references/schematic-readability.md) fully. Apply its visual gate separately from electrical correctness. A clean ERC or a successful export is not evidence that the drawing is readable. Reviewers return findings without editing; authorized writers repair and re-render, then verify preserved connectivity. Report unreviewed pages explicitly.

Keep UI motion permission separate from hardwired emergency power cut and explicit power inhibits. MCU firmware defaults are not guaranteed by schematic labels. Coordinate connector/pin changes with electrical, firmware and software consumers.

Simulation, if requested, must state model validity and omitted failure behavior. Neither simulation nor ERC certifies a safe circuit. No board energizing, physical safety tests or manufacturing release is implied.
