# Independent native-sync trial review — 2026-10-31

**PASS for repeating this qualified synchronization procedure against the unchanged canonical PCB.** This is source-transfer/preservation acceptance, not placement, routing, electrical qualification or fabrication approval. Reviewer performed no native edits; only this report written.

Saved trial board SHA256: `0ce6e2e335d0a39fe64a3a766c7a0670d6320ae3516d592065e77e06c4dcb00a`. Canonical main board remained `d74b0819d1f254a433cf89f2bd56f99043c4c00a31833dfef43664104520af9d` when independently checked. The main preimage must be checked again immediately before the parent applies changes.

## Checks and outcome

- Inspected `verify_sync.py` and `trial-verification.json`: expected reference inventory, explicit additions/removals/replacements, source paths, values/populated MPN fields, every numbered pad/net (including duplicate physical contacts), unique symbol paths, retained poses and native geometry/artwork/model/UUID/unit/attribute invariants are checked. Empty `zone_defaults` omission is narrowly normalized; no other setup/outline/keepout delta is silently ignored.
- Independently parsed the actual saved trial and current exported schematic graph: **609 exact (reference,pin)->net mappings PASS**. All eleven replacements' current native unit pin sets agree with the exported current symbols.
- Actual inventory **223**, with the intended16 additions/eight removals and H1–H4 retained. Parent's validator reports207 retained poses and196 non-replacement native footprints preserved; reviewed comparison includes pad geometry, models/artwork, attributes, unit maps and IDs. Independent non-footprint-root comparison also PASS, normalizing only headers/net tables and the empty `zone_defaults` omission.
- **No actual footprint has DNP set.** The eleven DNP preview entries did not become saved attributes; the preview-artifact explanation is supported by the actual result. Do not alter schematic DNP flags to compensate.
- TP1–TP20 actual saved attributes all retain `exclude_from_pos_files` after the qualified supported attribute restoration. Keep this restoration as a required step whenever native F8 updates fields from these current schematics.
- F2–F9/J8/J10 actual fabrication type is `through_hole`; MOD3 is `smd`. All eleven replaced footprints now have **zero 3D model entries**, while each replaced baseline footprint had one. No retired module/Molex/fuse model was misleadingly retained. Replacement 3D availability is explicitly pending.
- Additional independent comparison checks all pad primitives of all eleven replacements against their selected project library definitions, including paste-only windows and repeated contacts: PASS after narrowly normalizing numerical formatting, unordered layer lists, serialization order, explicit `remove_unused_layers no`, and native blanking of non-electrical paste-only pad numbers. MOD3 has17 pad primitives; F2–F9 have four each; J8 has20 and J10 has40. Copper positions/sizes/shapes/layers/drills and paste geometry match the selected definitions.

## Promotion constraints and remaining findings

Repeat the qualified native F8 operation with the same reviewed options, exact source/preimage binding and no extra edits. Restore only the twenty test-point exclusions; remove only the eight verified obsolete references through the qualified supported path; save/reopen and rerun the parity/preservation gate against canonical output. Do not substitute copying trial project settings or a whole-project directory for the qualified main-board operation.

Parent reports fresh trial DRC158 geometric findings,495 unconnected items and four parity findings for intentional footprintless placeholders K2,RPRE1,J7,J11, versus baseline151 geometric/474 unconnected/121 parity. Those are not a clean DRC or routing/placement completion claim. Larger replacement holders can overlap old staged components; these require the next component-placement pass, with source/net parity distinguished from physical copper shorts. This reviewer did not independently disposition every DRC item or requalify component ratings/3D/fabrication.

Read-only evidence used: actual trial/canonical saved PCB, current `after.net`, selected trial footprint libraries, baseline snapshot, parent validator source and report. No GUI, model/library edits, tooling changes, hardware action or manufacturing release.
