# Connector and arm-fuse standardization — 2026-11-01

Current checkpoint: requested schematic/PCB migration COMPLETE AND SAVED. User-approved native F8 replaced J3/J4 and synchronized the four intended arm pin-net changes. Kartik restored the20testpoint position exclusions and saved. Native zone refill and save then removed stale-fill clearances. Final board SHA256: `31b34c96c3e654da0a696db4c812e532c3e1aa7875f88f0311ebfd51e06ddcc5`.

Final verification: `saved-verification.json` PASS,223footprints/609logicalpins, all223poses/identities/unit maps/attributes retained. All non-replaced footprint objects retained apart from intended arm pad nets. Zone outlines/nets/UUIDs/settings, keepouts, board outline/stackup and project class values preserved; only computed zone fill was refreshed. Fresh `final-saved.net` exactly matches the verified source graph/fields. Independent source/library and native transfer reviews are in `arm/`.

Final saved DRC (`after-refill-drc.json`):462errors (unconnected items),156warnings;152geometry/library findings and4parity placeholders. Baseline had462unconnected,150geometry and14parity findings. The two remaining new warnings are J3 reference/body silkscreen at the top edge: its retained anchor(159,23) puts the new connector body atY19 versus board edgeY20. Move/reorient J3 and place its text during the user's next placement pass. This is an explicit placement handoff, not DRC-clean or fabrication-ready.

- Hash-verified backup of latest user-saved placement: `backup/`, `baseline-hashes.json`, `board-before-snapshot.json` (62 dependency/rule files).
- J2 uses Wurth691218410002; J3/J4/J6 now all use the same Wurth691137710002 5.00mm fixed terminal on schematic AND saved PCB. Pin1 positive, pin2 PACK_NEG, no mating plugs. MPN fields/quantity notes match. No J3/J4 DNP or obsolete3D model retained. Destination/voltage labels and strain relief required.
- Arm schematic now converter -> F5 -> K5 -> RSH2 -> arm output. Drive F3 -> K3 path unchanged. Four intended logical pin-net changes; coil/control, emergency and Kelvin connections preserved. Two arm notes and connector-sheet note updated.
- New `/Arm Safety/ARM_7V5_FUSED_POS` assigned to existing `PWR_ARM_OUT_UNSIZED`; all class sizes retained. Obsolete unused exact pattern remains harmless; broad netclass cleanup is outside scope.
- Root ERC before/after: 0 errors / 0 warnings. See `arm/verification.json` and fresh arm/connector PDF/PNG exports for schematic verification.
- PCB baseline:223 footprints, no track segments/vias; five zones are four mounting keepouts and the user-added PACK_NEG plane. Konnect flags arm net changes conservatively because zones exist, plus two footprint-ID replacements. Nothing was applied.
- Baseline saved-board DRC after schematic change, before transfer:462 errors,164 warnings;462 unconnected entries,150 geometry findings,14 parity findings. This is an incomplete placement/routing board, not a release candidate.

Next: resume user-led component placement; correct J3 edge clearance first, then the existing placement/library findings and routing. The final MCP sync dry-run was unavailable because F8 opened the schematic editor; fresh saved netlist, full609pin/source-field parity and independent native review establish this transfer. No hardware, purchasing or fabrication is authorized by this task.
