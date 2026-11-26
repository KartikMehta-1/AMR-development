# Connector routing review — 5 November 2026

Scope: read-only feedback on J8/J9/J10 front/back copper routing. No native schematic, PCB, library or project settings changed. UI zoom/active layer were used for inspection only. The open document is still the working project under `_cost_implementation_20261104/working`, not the canonical main project.

## Evidence and limits

- Exact open board identified through Konnect IPC. Live trace inventory:1105 segments,1023 F.Cu and82 B.Cu. Native UI shows43vias and68unrouted connections. Connector pad positions/nets/types read live through `get_component_pads`.
- Saved PCB SHA256 before and after review: `42655185f0b7f48e100bdf103fcb5f011810f9edb253395469603bc122395dbf`.
- Konnect `run_drc` with `refill_zones=true`, `sync_live_board=false`, `severity=info`, limit1000 completed against the saved file. Zone fill was analysis-only through kicad-cli. Result:68errors, all missing connections;170warnings, including165design findings and5parity findings. Zero short/clearance or other non-connectivity errors. Not a clean DRC or whole-design approval.
- Warning inventory:135library footprint differences,15silk-over-copper,6silk overlap,4silk-edge,3dangling tracks,2dangling vias,4missing optional footprints and1F3value mismatch. Connector-region warnings returned by the scope filter were library differences. No prior-snapshot warning-equality claim was made.
- Front/back/inner layer SVGs exported from the saved board. In1 has a plane fill; In2 has pad copper but no broad plane fill in this export. Live screenshot and exported-data front/back plots visually reviewed. Ground connectivity/capacity and converter layout are not fully assessed here.
- Semantic `get_editor_state` could not decode the schematic editor identity. Exact PCB IPC binding and CUA window inspection succeeded independently; no mutation or selection used that failed response.

## Findings and recommendations

1. **Shorten analogue-sense routing first.** Total routed copper per net is about135.7mm for `LOGIC_5V_SENSE_DIV` atJ10.13 and136.4mm for `MON_3V3_SENSE_DIV` atJ10.15. These totals include local branches, not solely connector-to-filter path length. Both bottom routes detour toX≈201mm and then return beneath the connector row. Prefer a more direct route from the local RC node to the connector, away from converter switching-current paths. Retain their RC components and quiet common return; no arbitrary plane split.
2. **Avoid unnecessary connector-side vias.** J8/J10 are plated through-hole connectors and their pads have front/back copper. Current panel-data and reset routes use short F.Cu escapes plus off-pad vias at both connector ends. Start or terminate directly on B.Cu at the same numbered connector pad where clearances permit. A strategic crossover via is fine when it genuinely simplifies the route; do not insist on zero vias.
3. **Shorten large low-speed detours where practical.** `PANEL_DATA_A` routes about71.3mm and `PANEL_DATA_B`61.3mm between headers roughly39mm apart. `ESTOP_STATUS_N` routes129.2mm in total and reverses around the panel connector before reachingJ10.19. DRC does not make these shapes electrically wrong; improvement is lower route length, smaller interference exposure and easier future routing.
4. **Use L3 ground to support B.Cu routing.** The adopted four-layer direction was L2 continuous PACK_NEG and L3 mainly additional PACK_NEG. L3 is not yet a broad ground plane in the saved export. Implement the planned L3 copper with deliberate stitching/return continuity before final acceptance of the back-layer routes. Preserve the converter's local AGND/PGND layout and any maker-required local clearances. See TI's [return-path explanation](https://www.ti.com/video/6245175641001).
5. **Retain signal/power width separation.** The ordinary connector signals are largely0.25mm. J10.1 uses a2.25mm main5Vfeed and J8.1/.11 a1.5mm main panel feed, with short smaller local escapes. This is the right distinction in layout intent; actual branch current/drop, pad necks and contact ratings still need checking. Tiny1mm-wide reset stubs and the1mm sense-node branches do not add useful signal-current capacity; ordinary signal widths can simplify those areas when editing.
6. **Do not assign a protocol from A/B labels.** Display `PANEL_DATA_A/B` physical layer remains undecided. If selected as a differential bus, route as the required pair; separate UART directions have different needs. Current separated A/B routes do not close that interface decision.

Positive findings: using F.Cu/B.Cu for crossovers is valid; most observed corners are45degrees; measured0.25mm signals have no configured clearance failures; red and blue traces crossing in plan view are not shorts unless connected by a pad/via. A standard signal via is sufficient for a signal transition; high-current PACK_NEG arrays are a separate design case.

Unfinished connector nets includeJ10.3/.4 I2C segments, J10.9/.11 bus sense, J10.18 arm inhibit, J8.6/.7/.8 indicator outputs and J9switch/emergency runs. These are incomplete work, not automatically faulty routes.

## Suggested first exercise

Try simplifying `PANEL_DATA_A`: highlightJ8.3 and follow it toJ10.23; consider starting directly fromJ8.3 onB.Cu and terminating directly onJ10.23 onB.Cu, using the shortest available clearance-compliant path. Refill/check afterward. Keep existing traces until deliberately rerouting their exact net. Avoid further detailed J8/J9 escape work if the combined connector change will be implemented next.

Artifacts: [DRC](drc.json), [three review views](connector-routing.pdf), [live connector-region export](live-routing.json), layer exports `front.svg`, `back.svg`, `inner1.svg`, `inner2.svg`. The review plots omit ground fills and via circles and are not fabrication artwork.
