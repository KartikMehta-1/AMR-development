# PCB-A lower-cost component migration implementation plan

> **For agentic workers:** Use the AMR electrical role and PCB operating harness. One native design writer; primary coordinator owns this plan and project documentation. No recursive delegation or commits.

**Goal:** Implement the accepted cost-reduction direction in the existing schematics and libraries and synchronize footprints to the PCB for a return to manual placement.

**Architecture:** Keep the existing three-board split, relay/emergency controls, four INA226 channels, USB software-off behavior and protected outputs. Substitute economical branch fuses and ordinary connector assemblies; replace expensive converter modules with complete branded controller-based circuits. Preserve externally visible sheet interfaces where possible.

**Tech stack:** KiCad 10.0.6, Konnect MCP, native CLI netlist/ERC/DRC/render exports, PCB Power four-layer board settings.

**Spec:** `PCB/_cost_review_20261030/cost-reduction-proposal.md`, accepted for implementation by Kartik in the current turn. Scope is schematic/library/PCB preparation, not fabrication release or hardware operation.

## Global constraints

- User confirmed KiCad schematic/PCB/project manager saved and closed before edits.
- Canonical project: `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro`.
- Baseline: `PCB/_cost_migration_20261030/baseline/`; 76 dependency files copied and SHA256 verified in `baseline-manifest.json`.
- Before exports: `before.net`, `before-bom.csv`, `before-erc.json`; native baseline ERC zero errors/warnings.
- All protected KiCad file modifications through Konnect MCP only. No shell/text patches, blind refresh, or patching tools to evade failures.
- Preserve the 200 x 200 mm outline, H1–H4, keepouts, stackup, netclasses, unaffected UUIDs/nets/3D links, existing placement and staged footprints. Unrouted parts are expected; do not claim routing or manufacture readiness.
- Existing custom symbols/footprints and native associations need retention/readback. The known `connect_pins` accidental-join path is quarantined; prefer explicit wire batches and independent netlist checks.
- Existing TDK/USB design subfolders remain historical and backed up. New library assets should be project-local and accurately documented.
- Keep required power protection and independent actuator emergency cuts. No power-mode or runtime/software changes, purchases, energizing or live robot tests.
- Keep Orin output target provisional at the existing 19 V assumption; carrier identity, startup/overshoot and thermal qualification remain explicit holds. No direct battery bypass is authorized by this implementation choice.
- F1 main positive-only external loop and Panasonic relays remain unless an equally complete, reviewed main-path change is actually designed. Never bridge F1 or use the branch 22.5 A holder in the main path.
- The user requests all lower-cost migration work complete before placement. Report any remaining converter/footprint gap honestly; a part-number swap is not a circuit implementation.

## Ownership

- Primary coordinator: backup, plan/progress, converter requirement decisions, documentation integration and final checks.
- Native electrical implementation lead: all canonical schematics, project-local libraries and PCB transfer. Parent does not concurrently mutate KiCad.
- Converter engineer: design recipes/calculations in `PCB/_cost_migration_20261030/converter-design.md` only; no CAD mutations.
- Independent safety reviewer: read-only focused checks, findings returned to native owner.

## Tasks and acceptance

### 1. Baseline and source identity
- [x] Inspect Git changes and closed editors/locks; preserve user work.
- [x] Verify dependency-complete backup and native before exports/ERC.
- [x] Capture board-only objects, footprint poses and associations before PCB mutation.

### 2. Economical sourcing, fuses and connectors
- [x] Same-MPN INA226 and U3: retain circuitry; add exact local supplier/price evidence fields without changing electrical identity.
- [x] F2–F9: use exact Littelfuse ATOF 0287 ratings from proposal with Keystone3557-2 holders, source-based footprint/pad maps, models where available. Distinguish holder and fuse element BOM quantities. The earlier178.6165 holder was rejected because its snap retention was not established for our1.6mm PCB. Schematic assignments complete; PCB transfer and installed service/model checks separate.
- [ ] J2/MOD1 ordinary power interfaces: economical AMASS variants with exact pad mapping, mechanically distinct rail assignments and protected live contacts; retain F1's special contract.
- [x] J10/J8: exact CONNFLY DS1013 keyed THT20/40 chosen and saved with explicit project-defined contact grid and new DS1016 harness. Logical consumer pins retained; native graph and physical readback pass. Manufacturer numbering/drop-in Molex interchangeability not claimed; harness fit/current/continuity qualification remains open.
- [ ] Update sheet explanatory notes and root text affected by substitutions.

### 3. Complete new converter circuits
- [x] USB TPS56837RPAR, retain 8 A converter capacity target, actual protected USB path and supervisor functions. Exact inductor/caps/support/pin maps implemented in canonical09;29translation checks, rootERC0/0 and bounded readability pass. PCB transfer and physical qualification separate.
- [ ] Orin LM51551DSSR-based boost with external switch, diode, inductor, loop/soft-start/UVLO and real output fault/inrush/OV protection. Retain normal compute power through actuator emergency stop, branch fuse and Kelvin monitoring interfaces.
- [ ] Source, calculation and independent design review before integrating high-energy topology changes. Physical prototype qualification remains open.
- [ ] Remove retired module-specific components only when their functions are replaced; document intended net delta and keep other sheets/interfaces unchanged.

### 4. Schematic/library review and PCB transfer
- [ ] Full before/after BOM/net comparison; reconcile all intentional pin changes and new/deleted parts. Hierarchical pin sync, direct ERC, current renders with readable functional grouping.
- [ ] Verify every changed symbol's physical pin/pad map and every new footprint's library resolution.
- [ ] Open exact board as needed for supported live IPC; preview/apply schematic sync using exact plan revision. Refresh only changed footprint artwork with guarded library refresh; never all footprints blindly.
- [ ] Preserve unaffected poses/UUIDs/models/outline/holes/constraints; stage new parts together for subsequent manual placement.
- [ ] Save/reopen evidence and native DRC; separate expected unrouted/placement findings from new library/parity errors.

### 5. Handoff
- [ ] Update component/sourcing/connector/power/layout/build-log/tracker documents affected by actual implemented changes. Record real per-board cost and remaining gates, without promoting estimates to quotes.
- [ ] Independent focused electrical/safety/readability review and resolve material findings.
- [ ] Provide exact updated sources, validation results, remaining qualification holds and the next manual placement block.

## Progress ledger

- 2026-10-30: implementation authorized; editors closed confirmed. Backups and exports completed; baseline ERC 0. Native implementation not yet begun at plan creation.
- 2026-10-30 continuation: supplier fields saved for U1/U2/U7/U8 and U3; USB/Orin complete circuit recipes independently reviewed at recipe level in `PCB/_cost_migration_20261030/converter-design.md`. This does not close native implementation or physical qualification. Orin core sizing75W; conservative protected-output allocation63W, with75W delivered requirement still open.
- Keystone3557-2, TPS56837RPAR/RPA0010A and Wurth744325330 local assets have native readback and disposable render evidence in `library-qualification.md`. New3D models remain pending; old modules' bodies must not be reused for the new circuits.
- Tool incident: creating missing custom fields on a compact legacy F2 symbol corrupted Sheet01. Failed file preserved; only Sheet01 restored byte-for-byte from the verified baseline (SHA256 AE3DB3B437D2CCECDB6EE2BDC758C7281C971F18056A0D3E2842AA0228209406). Fresh root export `recovered.net` succeeds; `recovered-erc.json` reports0errors/0warnings. Missing-field creation on compact legacy symbols is quarantined. No tool-code patches or reconstructed schematic text used; additional metadata may live in the external parts table.
- Fuse substitutions subsequently saved using existing fields only; `after-fuse.net` independently preserves all215 references and146 net memberships. PCB artwork transfer pending.
- Automatic approval review rejected full Sheet09 old-block removal for insufficient scoped replacement/recovery evidence. An incorrectly continued dependent placement left duplicates. Sheet09 restored byte-identical to baseline FF1E78C019DE752E04F35D07CB7F77A6833CD2F69017B962C7AB2D06317AD223; failed-state copy retained. Root `recovered-09-erc.json` reports0errors/0warnings. Replacement converters must be completed and reviewed on a disposable copy before a new canonical request. Dependent writes must abort on any refused/partial/uncertain prerequisite.
- Exact quantity1 converter cost screen disproves earlier whole-stage allowances. See `converter-cost-screen.md`; economical0.1% resistor alternatives are being selected before integration. No revised guaranteed board total is claimed.
- 2026-10-31: user explicitly continues schematic/footprint migration with placement deferred. New sole native writer `cost_finish` resumed the disposable candidate. USBv2 direct root ERC0/0 and independent29-check translation gate pass; v3 readability review passes. WE and Keystone courtyards corrected to enclose bodies; HotRod explicit local mask apertures added through supported native graphics (0.07mm expansion), independent source-geometry review passes, plotted check pending. Orin build and canonical converter/PCB transfer remain pending.
- Independent Gerber review confirms13mask regions and15paste apertures; actual minimum mask web0.085mm at diagonal corners (0.11mm only between parallel rows). PCBPower's current technical capability publishes0.08mm, while general design guidance recommends0.10mm. Retain vendor DFM confirmation before manufacture; do not describe the corner as0.11mm. Sources: https://www.pcbpower.com/technology/technical-capabilities-rigid-pcb and https://www.pcbpower.com/page/design-guideline .
- Parallel ownership clarified: `cost_finish` owns canonical native files and candidateUSB09. `orin_candidate_build` owns candidate08 plus its NEW separate candidate-local Orin_CostMigration library and candidate-only library tables. No concurrent writes to the same file. Canonical Orin integration remains with `cost_finish` after review. Parent owns docs and exported-net checks; `converter_final_review` is read-only.
- CanonicalUSB milestone SAVED: exact scoped09replacement now applies successfully through Konnect; `canonical-usb.net` independently passes29translation checks and192retained-reference external graph checks, rootERC0/0.21physical USBparts,219totalcomponents/145nets. PCBstillpreimage. Parent captured full parsed PCB preservation snapshot `board-before-full.json` (215footprints,H1–H4,fourruleareas,fourEdge.Cuts,zero tracks/vias; SHA256d74b0819d1f254a433cf89f2bd56f99043c4c00a31833dfef43664104520af9d) and full project backup `project-before.json` (31e7ef7bfb8ccbc44473e1bdc4149e3f1f3e7c78dfe561a3ebf47351710f847a).
- Native launch diagnosis: `launch_kicad_ui` project parameter must point to the.project, not.PCB; the wrong path left a manager error modal. Coordinator dismissed the prompts and opened PCB from the actual project tree. IPC now identifies exact canonical PCB; no geometry/source edits performed by that UI opening. KiCad10 editor is hosted in kicad.exe rather than a persistent pcbnew.exe process.
