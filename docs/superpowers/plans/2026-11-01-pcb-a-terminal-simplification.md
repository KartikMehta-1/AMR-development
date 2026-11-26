# PCB-A fixed terminal migration

Goal: reduce connector cost and assembly complexity under Kartik's instruction to use simplified fixed terminals wherever suitable.

Scope: J2 drive output -> Wurth 691218410002 (30 A catalog, 7.62 mm); J6 USB output -> Wurth 691137710002 (16 A cULus / 24 A VDE, 5 mm); MOD1 -> two 691137710002 terminal blocks preserving its four logical nodes. Retain F1, J1/J3/J4/J8/J9/J10 and all protection/current settings. Independent selection review: `PCB/_terminal_simplification_20261101/selection-review.md`.

This implements the connector recommendation already discussed and authorized. It does not integrate the bare XL4016 regulator or establish its mounting-hole geometry. The MOD1 footprint represents two PCB-A terminals, not the regulator body or standoffs.

- [x] Inspect current exported BOM/netlist, permissions, lock/editor state and branch allowances. Obtain editor closure; preserve current work.
- [x] Make and hash-check dependency-complete backup; snapshot saved board and baseline ERC.
- [ ] Verify exact manufacturer drawings, project top-view numbering, drills and body/courtyard geometry. Reuse existing exact library assets if available; otherwise create through Konnect and query back.
- [ ] Qualify library/schematic changes on a disposable project copy. Preserve all refs, symbol UUIDs, hierarchy and every net membership. Check updated MPN/manufacturer/datasheet/assembly quantity and obsolete mate fields.
- [ ] Apply verified schematic/library changes to canonical project; export and compare graph/BOM, ERC and changed-sheet visual output.
- [ ] Preview PCB transfer. Apply through supported MCP only; a native GUI fallback requires a new task-scoped exception. Preserve all placements, board-only objects, project settings and unaffected native footprints/models/attributes/unit maps.
- [ ] Verify saved PCB pad nets, intended artwork/fields, source parity and DRC delta. Remove misleading old connector models; do not claim missing new models are populated.
- [ ] Update connector/pin/harness plans, component closure, build log and tracker with actual completion and remaining layout/thermal/assembly holds. Obtain focused independent review.

Engineering limits: catalog current is a candidate-selection screen, not hot-enclosure or short-circuit qualification. Wire clamping, strain relief, screwdriver access, vibration, terminal/copper heating and fuse fault coordination remain prototype validation tasks. No energized tests, ordering, release or unrelated schematic changes.
