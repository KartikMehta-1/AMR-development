# Independent PCB synchronization review — 2026-10-31

Read-only review; only this report written. No schematic, board, project, library, live-editor or tool mutation. Parent owns synchronization. User authorized a task-scoped native F8 exception after MCP safely refused; that permission is not a waiver of exact-delta/preservation checks.

## Verdict and principal risks

The proposed reference migration is bounded and internally consistent. The 15 changed symbol paths are confined to the Orin input / USB converter redesign. Same-reference relinking is justified by matching sheet UUIDs, complete current connectivity and explicit prior replacement scopes, rather than reference strings alone. It is not a claim that all 15 retained parts perform the same old function. Qualify native F8 on the disposable copy before the canonical board.

- MOD3 is a different device/package: old 22-contact TPSM module to 10-contact TPS56837 controller. Its old pad identities/nets must not be retained.
- C63 is repurposed from USB output bypass to bootstrap capacitor; R94 from old RT programming to new MODE. The same footprint does not mean unchanged circuitry. All affected converter placements need later review.
- Do not auto-delete all unmatched footprints: H1–H4 are intentional board-only mechanical parts. The tool identity count of 27 is not 27 truly obsolete parts.
- Keep existing arbitrary model/custom artwork for non-replaced footprints. Replacement footprints must use the selected new library geometry and must not inherit misleading old module/Molex models. No blanket library refresh.

## Exact inventory acceptance

| Category | References | Count |
|---|---|---:|
| Add physical footprints | C65, C66, C70, C83, C84, C85, D15, D16, L5, R112, R113, R114, R115, R96, R97, U14 | 16 |
| Retire obsolete footprints | C50, C52, C53, C54, C55, MOD2, R90, R92 | 8 |
| Replace footprint library identities | F2, F3, F4, F5, F6, F7, F8, F9, J10, J8, MOD3 | 11 |
| Preserve board-only | H1, H2, H3, H4 | 4 |
| DNP / no assigned footprint, do not add | J7, J11, K2, RPRE1 | 4 |

215 + 16 - 8 = **223 final footprints**, comprising 219 assigned schematic references plus four mounting holes. With delete-unmatched disabled, intermediate native F8 may retain the eight obsolete references: **231** before their explicitly scoped removal. Counts alone do not prove identity or connectivity.

Footprint replacements: F2–F9 -> `AMR_CostMigration:Keystone_3557-2_ATO_19.81x6.73mm`; J8 -> `AMR_CostMigration:Connfly_DS1013_20SSIB1_B_0_ProjectGrid`; J10 -> `AMR_CostMigration:Connfly_DS1013_40SSIB1_B_0_ProjectGrid`; MOD3 -> `AMR_CostMigration:TI_RPA0010A_VQFN-HR_3x3mm`. F2–F9 retain numbered contacts 1,2; J8 retains 1–20; J10 retains 1–40. Connector harness/project-contact-grid qualification holds remain.

## Symbol-path identity audit

Current exported component paths are unique; saved nonempty board paths are unique. None of the 15 retired symbol paths is now assigned to a different current reference. All remaining common references have unchanged paths. Parent sheet UUIDs are unchanged. Old/new final symbol UUIDs below document the exact permitted relinks.

| Reference | Same parent sheet UUID | Old symbol UUID | Current symbol UUID |
|---|---|---|---|
| C51 | `/d72efa89-0a3d-489b-ab95-a7285390ef71` | `a16e1d86-4e36-4668-a86c-afcdebb7544e` | `f20869f4-2058-45d7-8532-7f1400c521a9` |
| C56 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `03d0f4dd-231c-4ceb-aa76-23be16e9fa14` | `9099b5aa-25f4-47d2-a781-b2846e9c0a8e` |
| C57 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `d5b685e8-5c48-4bb6-bd85-d0bcc0688ee7` | `3ec460ec-e962-469d-8a53-cc0fbca528d5` |
| C58 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `c0b1ea1c-b31a-4221-b42b-510668b0b563` | `fb723b9e-fbf5-4008-a5e2-efcf59463abc` |
| C59 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `c7ee7ee3-f433-4c07-a5a1-08ef130f53d8` | `1566ff8a-3ca0-4ea1-9a2b-71971fdf15b8` |
| C60 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `6b90958d-f575-4212-b695-6417fe6ae8a4` | `1abe207d-515c-463d-a9c1-8eff88879852` |
| C61 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `a173ce14-28f4-472f-8f4d-b041687297af` | `0a450aa7-40ac-4628-a4d0-2dbe4ac6a341` |
| C62 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `f8f71ca1-db2a-42fb-b68d-210b6728792b` | `a977646a-79f9-4646-8276-c71d9e50eb0b` |
| C63 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `6c951aac-8069-49de-96ba-a1f3d3914cea` | `3f62e55d-a4a0-4c5a-afe9-e9e3c501274c` |
| C64 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `cbefabf9-da02-4b3f-b381-1521697d5f05` | `4db34881-a7ae-464b-9210-4475866c006e` |
| MOD3 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `5e3171d6-c091-4d17-a321-652281163faf` | `c911092c-9e1c-446f-b756-93bd6751c763` |
| R91 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `b8fe794b-e0bf-4598-a1a7-6cad2a04b6db` | `eea7fe5d-c8cc-4827-b038-53917a222998` |
| R93 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `fcc389f6-6beb-49de-bab4-cb52efd4b056` | `c21e77a7-616f-49d6-9d9a-7e068db571a7` |
| R94 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `1887b133-ae2d-4299-a27c-7eafd24f4df0` | `cac9e576-7fa7-457d-a5b6-5e114e8a1201` |
| R95 | `/c3df002b-662d-41f8-9cbe-2c31e65eb51d` | `9fd41571-018a-441f-990c-cc204036296a` | `97e9e9e2-6573-4c21-9d58-4c620d01341b` |

All eight obsolete footprint paths are absent from current exported component paths. Seven are from the retired Orin converter block (C50,C52–C55,MOD2,R90); R92 is from the replaced USB block. H1–H4 have no schematic path and are retained. The USB scope explicitly rebuilt MOD3,C56–C64,R91,R93–R95 while retiring R92; Orin manual migration explicitly retained C51 function/reference while the actual symbol instance changed.

## Connectivity acceptance

The current export is the authority for **every numbered pad**, including NC nets and repeated pads. Compare exact current (reference,pin)->net membership after synchronization; do not accept net-code-number matching alone.

Current retained refs with any old-pad net-name difference: C51, C63, C64, F6, MOD3, R91, R93, R94, R95, RSH3.

| Reference / pad | Saved-board net | Intended current net |
|---|---|---|
| C51.1 | `/Branch Fuses{slash}ORIN_CONV_FUSED_POS` | `/Branch Fuses{slash}ORIN_INP_FUSED_POS` |
| C63.1 | `/Regulators Logic{slash}USB_5V` | `Net-(C63-Pad1)` |
| C63.2 | `/Arm Safety{slash}PACK_NEG` | `Net-(MOD3-SW)` |
| C64.2 | `/USB Converter/FB_LOCAL` | `/USB Converter/USB_FB` |
| F6.2 | `/Branch Fuses{slash}ORIN_CONV_FUSED_POS` | `/Branch Fuses{slash}ORIN_INP_FUSED_POS` |
| MOD3.1 | `/Branch Fuses{slash}USB_AUX_FUSED_POS` | `/USB Converter/USB_EN` |
| MOD3.10 | `/Regulators Logic{slash}USB_5V` | `/USB Converter/USB_MODE` |
| MOD3.11 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.12 | `Net-(MOD3-RT)` | `` |
| MOD3.13 | `unconnected-(MOD3-PG-Pad13)` | `` |
| MOD3.14 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.15 | `Net-(MOD3-SYNC_MODE)` | `` |
| MOD3.16 | `unconnected-(MOD3-NC-Pad16)` | `` |
| MOD3.17 | `/Branch Fuses{slash}USB_AUX_FUSED_POS` | `` |
| MOD3.18 | `/Branch Fuses{slash}USB_AUX_FUSED_POS` | `` |
| MOD3.19 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.2 | `Net-(MOD3-RBOOT)` | `/USB Converter/USB_FB` |
| MOD3.20 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.21 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.22 | `/Arm Safety{slash}PACK_NEG` | `` |
| MOD3.3 | `Net-(MOD3-CBOOT)` | `/Arm Safety{slash}PACK_NEG` |
| MOD3.4 | `unconnected-(MOD3-SW-Pad4)` | `unconnected-(MOD3-PG-Pad4)` |
| MOD3.5 | `/Regulators Logic{slash}USB_5V` | `/USB Converter/USB_SS` |
| MOD3.6 | `Net-(MOD3-SYNC_MODE)` | `Net-(MOD3-SW)` |
| MOD3.7 | `/Arm Safety{slash}PACK_NEG` | `Net-(MOD3-BOOT)` |
| MOD3.8 | `/USB Converter/FB_LOCAL` | `/Branch Fuses{slash}USB_AUX_FUSED_POS` |
| MOD3.9 | `/Regulators Logic{slash}USB_5V` | `/Arm Safety{slash}PACK_NEG` |
| R91.2 | `Net-(R91-Pad2)` | `/USB Converter/USB_FB` |
| R93.1 | `/USB Converter/FB_LOCAL` | `/USB Converter/USB_FB` |
| R94.1 | `Net-(MOD3-RT)` | `/USB Converter/USB_MODE` |
| R95.1 | `Net-(MOD3-RBOOT)` | `Net-(MOD3-BOOT)` |
| R95.2 | `Net-(MOD3-CBOOT)` | `Net-(C63-Pad1)` |
| RSH3.1 | `/Regulators Logic{slash}ORIN_CONV_OUT_POS` | `/Regulators Logic{slash}ORIN_OUT_POS` |

Blank new entries for old MOD3 contacts 11–22 mean those contacts are removed by the package replacement; they must not survive as orphan pads. C56–C62 retain identical numbered-pad net assignments despite new symbol UUIDs. C51 retains its input-capacitor role on renamed Orin fused input.

RSH3 is not replaced: pad1 changes from `ORIN_CONV_OUT_POS` to the protected `ORIN_OUT_POS` shared by U14 pads17–24, C83.1, C84.1, D16.1. Pads2/3 remain the two Kelvin nets; pad4 remains Orin load positive. Input power feeds F6 -> U14 input, then U14 output -> RSH3 -> Orin connector. This is intended electrical redesign, not a cosmetic rename.

## Preservation / trial gates

1. Bind exact source and preimage below; trial must use copied project-local libraries without altering immutable backup or canonical project. Preview must contain no additional relinks, additions, deletions or footprint replacements.
2. Native F8: replace changed footprints enabled; delete unmatched disabled; reference relink enabled only for the audited identity migration. Reject unexpected preview operations. Apply only under the current task-scoped native exception.
3. Save/reopen the trial and independently compare actual native objects: exact reference sets/library IDs, fresh symbol paths, all numbered pad nets, geometry, attributes, units/unit/pins, MPN/manufacturer fields, DNP/BOM/position exclusions, models and custom artwork. Non-replaced retained footprints must preserve pad geometry, pose and board side; expected net/field/path serializer deltas must be classified explicitly.
4. H1–H4 geometry/poses/UUIDs and keepouts; Edge.Cuts 200x200 outline; layer/stackup/design setup and all unrelated graphics must survive. Net renumbering, generator/version text or serializer normalization alone are not physical changes; compare normalized meaning.
5. Baseline has zero segments/arcs/vias and four no-net mounting rule-area keepouts. No existing routed copper is at stake, but MCP refusal remains a refusal: do not force its apply path. Trial must not introduce routing/copper pours or lose the keepouts.
6. If native F8 retains the eight obsolete references, remove exactly those eight via the parent-authorized supported path, then require final223 inventory. Native-save persistence and a fresh DRC are separate from graph acceptance; existing/off-board placement findings must be baseline classified rather than mistaken for fresh regressions.
7. Only after trial acceptance repeat the qualified operation against unchanged canonical preimage and verify all postconditions again. No placement optimization, routing, purchase, powering or manufacture release is implied.

## Sources / checks / limits

Saved source evidence:
- Canonical PCB and backup/snapshot agree SHA256 `d74b0819d1f254a433cf89f2bd56f99043c4c00a31833dfef43664104520af9d`.
- Current saved schematic export `PCB/_led_selection_20261031/after.net`, SHA256 `8b86e22c4562b23edf90bc0c46b4078b9756eeed96b32d5a17a5306c6401be1a`.
- Current BOM `after-bom.csv`, SHA256 `4c33ce7d38a925bc0499ebae2dc331120eca8948b16c6238f73d7c3680f9b5ab`; 223 rows / 219 assigned footprints.
- `PCB/_pcb_sync_20261031/board-before-snapshot.json` supplies complete saved footprint/native structures absent from compact live inventory; parent live enumeration independently reports215.
- Prior intent: `PCB/_cost_migration_20261030/usb-canonical-replacement-scope.md`; current `PCB/_orin_direct_feed_20261031/manual-replacement-guide.md`. Historical boost migration text in native-progress.md is superseded by the current direct-input schematic.

Checks run: read-only Python export graph parser plus complete saved snapshot comparison; exact add/retire/replacement sets; path uniqueness and old-path reassignment checks; all common old-pad net membership differences; direct canonical SHA256 equality with backed-up snapshot. No malformed/duplicate reference or path found. No GUI action or DRC run by this reviewer. Footprint dimensional/rating/thermal/3D correctness is not requalified by this synchronization audit.


## Focused follow-up: unexpected DNP / test-pad attributes in native preview

Read-only diagnosis after `trial-preview.txt`, before trial apply. All selected saved trial symbols F2–F9,J8,J10,MOD3 explicitly have `dnp no`, `in_bom yes`, `on_board yes`. Their selected replacement footprint libraries have only through_hole/smd fabrication type, with no DNP flag. The saved old footprints likewise have no DNP. CLI-exported BOM and netlist agree: these assembled parts are not DNP. Do not change schematic DNP flags to counter the preview.

**Strong explanation for the eleven DNP preview entries:** primary KiCad10.0.6 updater source distinguishes real replacement from dry run. Dry run reports the new footprint but continues with the old footprint object/ID; variant synchronization then treats any non-base footprint ID as a DNP stand-in, independently of the Update Fields option. The eleven entries exactly match all eleven footprint-ID replacements. This predicts misleading preview text while real replacement may save correctly; actual saved trial evidence is still required. [KiCad10.0.6 updater source](https://raw.githubusercontent.com/KiCad/kicad-source-mirror/10.0.6/pcbnew/netlist_reader/board_netlist_updater.cpp), replacement lines312–361 and variant processing lines1229–1357. This is code-based inference, not an observed trial outcome.

Historical upstream [issue24586](https://gitlab.com/kicad/code/kicad/-/issues/24586) reports related false DNP behavior, with a fix listed in the official [10.0.5 release](https://www.kicad.org/blog/2026/07/KiCad-10.0.5-Release/). Do not identify the current behavior as that exact already-fixed defect without a reproducer.

**The TP exclusions are a separate actual synchronization risk:** baseline TP1–TP20 have board `exclude_from_pos_files`; saved schematic symbols have no corresponding position-exclusion property. The native field/attribute update reconciles this difference by removing the board-only exclusion. Bare test-pad placement exports must retain these exclusions.

Bounded recovery proposal: apply only to the already-disposable trial under the approved native exception, save, then inspect all eleven replaced parts' actual DNP and twenty TP exclusions. If DNP is absent as predicted, record preview artifact with observed native postimage. If present, stop canonical transfer until a supported targeted attribute correction has been qualified. With Update Fields enabled, restore TP1–TP20 position exclusions using supported PCB properties/MCP editing, explicitly limiting changes to that attribute; qualify and repeat as part of the whole sync procedure. Keeping Update Fields disabled can preserve the exclusions but leaves deliberate MPN/field updates unapplied; it is not a complete final synchronization by itself. No direct native text patch, phantom schematic DNP toggle, package/part substitution or tool-guard bypass is justified.
