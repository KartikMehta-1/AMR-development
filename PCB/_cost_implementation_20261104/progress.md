# PCB-A cost implementation — 4 November 2026

Authority: Kartik requested all shortlist changes, including symbols, footprints and PCB, and authorized MCP and screen operation. Preserve current placement/routing and unrelated native data. No procurement or hardware operation.

Canonical project: `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A`.

## Final status — complete in canonical project

All technically accepted cost substitutions, including onboard MAXI F1, are saved in the main schematic/libraries and PCB. U14 was retained for current/thermal margin. Native Save a Copy promoted the reviewed board; main and working SHA256 both `c9702349341d475799caa207212b854ab4ea2c2e419ab731540603cb8366445b`. Thirteen promoted assets hash-match; project settings unchanged. Canonical root ERC0/0. Independent review accepted the final copy; preservation/connectivity PASS. Saved/refilled DRC has0non-connectivity errors,289missing connections,151design warnings and4existing parity placeholders, with no new warning records. All221poses retained;417original tracks/14original vias exact; only bounded relay connections repaired. [Completion and next steps](status.md).

## Plan

1. Confirm saved/closed state; make dependency-complete, hash-verified backup and baseline exports/checks.
2. Qualify resistor, L5, relay, F1 and power-IC candidates against exact manufacturer sources. Root is sole native writer; specialists research read-only.
3. Make/reuse verified symbols and footprints, including pin/drawing-view evidence; update fields and explanatory notes.
4. Preview and synchronize PCB. User authorized native GUI for this task if guarded MCP synchronization cannot perform the required footprint migration.
5. Verify exact intended connectivity/identity deltas, retained poses/routing/native metadata, updated library mappings, ERC/DRC and readable affected sheets. Report any real qualification or placement/routing holds.

## Execution record

- No KiCad processes or lock files observed before backup; IPC endpoint unavailable, consistent with closed editors.
- Proposed candidates: R43–R49; L5; K1/K3/K5; MOD3; conditional U14; F1 to onboard MAXI30A fuse/holder.
- Candidates remain subject to technical acceptance. Unsupported substitutions will not be presented as qualified changes.
- Baseline backup/manifest in this directory:81files,12.24MB; saved-board SHA256 `cfb95cf67caf39bb1d0cb4954a9ffb171036170270aad00e7b671e0fdd344575`;221footprints. Baseline root ERC0errors/0warnings.
- Working-copy changes applied: R43–R49 cost families, L5 Bourns3R3M, MOD3 TPS56836, Hongfa K1/K3/K5, onboard MAXI F1. New relay symbols retain original wire endpoints; K3/K5 output physical pin changes4->5 and unusedNC4 gains no-connect.
- U14 RETAINED after specialist assessment: lower-cost8A device reduces headroom and raises hot conduction loss, cannot close90W/11V reserve. Routine engineering decision; no user blocker.
- Manufacturer-based relay and MAXI footprints plus explicitly provisional envelope3D models created; L5 reuses existing SRP1265A footprint/package model. K3/K5 footprint origin anchored toCOM3 for placement continuity. K1 retains central30/87power pad positions and adds maker-required physical leads.
- Working root ERC0errors/0warnings after migration. Native F8 needed: guarded MCP dry-run returned five `footprint_id_changed` conflicts and applied nothing. User's current authorization covers native GUI migration.
- Native F8 applied all13reference updates; initial saved preservation PASS:221footprints, original poses/UUIDs,425tracks/14vias, unrelated footprints and all20TPposition exclusions exact. Native F8's preview 'Do not place' messages on replaced footprints did not result in DNP flags in saved data.
- Zone refill saved successfully. DRC identified NEW coil-pad2 shorts to old coil-positive stubs at K3/K5. These moved-pin collisions must be repaired before promotion. Bounded routing exception: replace the five implicated coil-positive segments and three obsolete coil-low pad stubs; preserve all other tracks/vias. New short coil routes0.5mm,0.6/0.3mm vias; relay coil current<70mA screen. Independent reviewer confirmed only zone fills changed outsidefootprints before this bounded repair.
