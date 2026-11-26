# Independent saved-source review: J8/J10 right-angle migration

2026-11-02. Sole write: this report. Native designs, models, GUI and tooling were not modified by this reviewer.

## Verdict

GO for semantic source preservation on final post-refill working candidate SHA256 `79e98ac9780cac128001069712f05c6b9ae210c8316c1a67823174298e22687f`. Independent comparison confirms the only post-refill root differences are zone fill-cache children; zone definitions/rules remain exact. This is not electrical, harness, fit, hardware or fabrication approval.

## Findings and bounded exception

- The earlier saved working candidate `6ac59555ba09471484826ddb2e53d3319b05cecdc8c853186346a408df4a7dd7` lacked `exclude_from_pos_files` on TP1-TP20. This was a real unrelated change, not UUID noise. All 20 exclusions are restored in candidate `3452d0...`.
- Native update/undo regenerated 114 property UUIDs across 28 footprint references. This is acceptable only as an explicitly disclosed metadata exception: remove the direct `uuid` child of footprint `property` nodes for comparison, retaining every other field datum. No recursive UUID normalization is acceptable. This review does not claim all UUIDs were preserved.
- Candidate contains 6,219 UUIDs, all unique. None of the retired property UUIDs appears anywhere in the saved candidate, so no dangling member/reference to those IDs was found. Footprint, pad and units identities are not normalized.
- Physical factory numbering, harness mirror/continuity, key datum, seating, contact heights, cable current/drop and mating/service clearance remain HOLD. KEYTOP is a provisional visual selection supported by an exact 20-contact distributor photograph and a 40-contact family inference.

## Independent checks

Read-only inline Python imported the existing parser/snapshot helper without its command-line writer. It compared `board-before-snapshot.json` with the saved working board, and independently compared `before.net`/`after.net` through the existing graph reader.

- 221-footprint inventory held; every footprint pose held.
- All 219 unrelated footprint complete trees match after only the direct-property-UUID exception; field content, placement, visibility, attributes, models and graphics are otherwise exact.
- J8/J10 complete 60 pad subtrees are exact, including pad UUID, position, shape, dimensions, drill, layers, nets and all remaining pad metadata.
- J8/J10 footprint UUID, placement, layer, schematic path, attributes and unit records are exact. Both FPIDs and every planned custom field agree with `footprint-plan.json`.
- Entire board-root/non-footprint tree is exact before refill; no net-table, header or geometry normalization was needed for this candidate.
- Schematic graph: 221 components, 149 nets; exact net-membership equality; only J8/J10 component records changed. This independently agrees with `source-verification.json`.
- Both changed model associations use scale 1, rotation 0, offset 0. J8 asset/working/canonical bytes all SHA256 `1ce2fdfbdf49eb6030b7ad35ac4c18427d201795b6c458d047ea25f56ce47a55`; J10 all `017fb44ab457b1767be2ac405e5aed2fd0063147bc9e1a63102f97cfa213eccb`.
- Read-only Konnect `get_footprint_info` inspected both new canonical libraries. Their 20/40 pad grids satisfy odd y=0, even y=2.54, columns along +X at 2.54 mm. Their fabrication body bounds are J8 X=-5.07..27.93 and J10 X=-5.07..53.33, both Y=-10.94..-2.14; descriptions state local -Y mating and retained provisional holds.
- Canonical main board independently remains baseline SHA256 `4c572105482542056deb5680bbd6077aba764ffc84cb9b8010e927602ab7f7f3` at this checkpoint.
- Inspected `07-note-after.png`: changed note is readable and explicitly documents project numbering, outward mating, KEYTOP provenance and harness/current/fit HOLD. This bounded note inspection is not a whole-schematic visual pass.

## Remaining handoff

Final saved candidate was independently re-parsed: unrelated footprint trees remain exact with the same bounded property-UUID exception; both complete connector pad trees remain exact. Native `before-drc.json` and `after-drc.json` were compared as multisets of entire JSON records, including rule, severity, descriptions, positions, owners and item UUIDs: **zero added DRC records in any category**. Violations fall from 236 (88 errors,148 warnings) to 148 warnings, with exactly 88 records removed. All 455 unconnected records and all four optional schematic-parity warning records are exact matches before/after. The removed records concern zone-related geometry after refill; this does not qualify copper sizing or prove routing complete. DRC evidence was inspected, not rerun by this reviewer.

Primary owner combines this hash-bound preservation GO with its native rendered evidence, then performs promotion/reopen under its write authority and verifies the promoted saved identity. Do not imply that native F8's default exclusion loss was harmless or that property UUID normalization repairs it. Context snapshot validation remains stale-source FAIL; no snapshot was rebased.
