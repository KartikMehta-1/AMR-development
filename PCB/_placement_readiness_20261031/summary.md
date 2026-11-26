# PCB-A part and placement-readiness audit — 2026-10-31

Review-only. Active schematic/project/board unchanged. All inventory evidence is bound to saved files. The live PCB inventory MCP call returned AS_UNHANDLED/GetOpenDocuments, so the saved PCB was inspected read-only with the existing preservation parser. No live/unsaved PCB state is claimed.

## Schematic inventory

-223 component rows;219 have footprint assignments. The four intentional blank-footprint DNPs are J7,J11,K2,RPRE1.
-All43 distinct assigned footprint library entries resolve through MCP with the exact project context.
-All219 assigned symbols' pin numbers match their footprints' numbered pads; no missing or extra numbered pads. This is a consistency check, not proof of every manufacturer's dimensions/functions/polarity.
-188 populated MPN/Manufacturer Part Number pairs agree. No conflicting populated pairs.
-10 purchased component references still need MPN fields: U14,D15,D16,C85,R112,R113,R114,R115,D6,D9. Exact proposals and evidence are in mpn-review.md; LED land/polarity qualification remains pending.
-20 bare copper test pads need no purchased MPN. Four DNP placeholders are intentional. MOD1 remains an existing-module assembly boundary and needs an explicit assembly/procurement description rather than an invented IC MPN.
-F6 part fields now correctly identify the10A candidate0287010.PXCN; holder unchanged.

## Saved PCB reconciliation

Saved board has215 footprints. Before placement:

1. Replace11 footprint assignments: F2–F9,J8,J10,MOD3.
2. Add16 missing references: C65,C66,C70,C83,C84,C85,D15,D16,L5,R96,R97,R112,R113,R114,R115,U14.
3. Retire8 obsolete references: C50,C52,C53,C54,C55,MOD2,R90,R92.
4. Preserve board-only H1,H2,H3,H4 and existing outline/stackup/keepouts/retained placements and model assignments. Expected inventory after these changes:223 assigned schematic/board-only footprints (219+4 mounting holes).
5. Synchronize changed component fields/values and nets; inventory-audit.json lists16 differing value strings, some formatting-only.

Use a reviewed native Update PCB from Schematic preview after closing MPN/library decisions. Do not blindly refresh every footprint from library: placed 3D/model/custom-artwork settings need preservation. A library assignment being present is not evidence that its old placed board copy has already been replaced.

## Sequence

Finish MPN fields and package-specific holds -> save/export/BOM/ERC -> reviewed schematic-to-PCB synchronization -> verify exact reference/footprint/net delta and preserved board features -> resume block placement -> route and complete board/thermal/manufacturing checks.

Current footprint/rating holds remain in the component closure and individual qualification reports, including custom module/connector/relay/shunt assets. This inventory audit does not convert provisional choices into manufacturing readiness or require prototype measurements to be invented before placement planning.

Evidence: schematic-bom.csv,schematic.net,inventory-audit.json,footprint-library-readback.json,pad-coverage.json,mpn-review.md. Commands: audit_inventory.py and check_pad_coverage.py completed successfully; pin/pad coverage has zero findings. No DRC, hardware check or PCB transfer was performed in this audit.
