# Panel controls and retained arm regulator — sourcing check 2026-10-31

Read-only design research; only this report was written. No KiCad source, design contract, role memory or source snapshot changed. No purchase or hardware check performed.

## Current selections and cost treatment

| Item | Qty | Actual recorded status | Indian price evidence | Cost treatment |
| --- | ---: | --- | --- | --- |
| Emergency mushroom | 1 | IDEC XW1E-BV412MR selected assembly; electrical/mechanical qualification still HOLD; supersedes ABB | [Industrybuying exact model](https://www.industrybuying.com/push-button-switches-idec-IND.PUS.723032157): Rs3599 +18%GST = displayed Rs4247 inclusive; direct import from Japan, stated ships within25days | Planning allowance Rs4247; shipping/PIN-code and current orderability unverified. Indexed page was crawled5months ago; direct fetch failed, so this is not a live checkout quote |
| Main ON/OFF | 1 | Maintained low-current hardware command; exact manufacturer/model still TBD | No selected SKU to price | TBD, do not silently assign generic rocker price |
| STM Reset | 1 | Recessed momentary service contact; exact model and PCB-B reset conditioning TBD | No selected SKU to price | TBD |
| Orin Power | 1 | Momentary graceful shutdown/wake request; exact model and installed carrier interface TBD | No selected SKU to price | TBD |
| MOD1 arm regulator | 1 | Retain existing REES52 XL4016E1 buck assembly, set approximately7.5V for one7.4V SO-101 | [REES52 RS1884](https://rees52.com/products/xl4016e1-dc-4-40v-to-dc-1-25-36v-8a-buck-converter-voltage-regulator-36v-24v-12v-to-5v-rs1884): Rs209, open-page stock2. [RS4191](https://rees52.com/products/xl4016e1-200w-step-down-power-supply-module): Rs139, stock514 | Rs0 additional purchase if existing module is reused. Rs209 is a replacement-family reference, NOT confirmed exact installed-board match; tax inclusion unspecified, shipping extra at checkout |

Prices/stock are page observations, not a quotation or reserved stock. REES52 pages contain generic 'Sale Sold out' template text despite positive stock/Add to cart. Stock observations also differ from search snippets; confirm orderability before buying. No exact XW1E-BV412MR price found at requested Robu/Evelta/element14 sources; Industrybuying is the located India-facing exact-model listing. Do not imply Indian local stock for its imported item.

Drive/arm Enable and Disable, fault reset and USB power cycling are UI functions. There are no physical switches to purchase for those functions. PCB-C remains a planned board, not a released panel assembly.

## Mounting and qualification

[IDEC India exact part](https://www.idec.com/en-in/switches-indicator-lights/switches-pushbuttons/emergency-stop-switches/xw-22mm-estop/xw1e-bv412mr) confirms22mm mounting hole,40mm red non-illuminated head, two main NC plus one auxiliary NO, M3 screw terminals and push-lock/pull-or-turn release. This is a panel-supported terminal/harness assembly, not a directly soldered PCB-C switch. PCB-A does not acquire a new on-board E-stop part. Retain independent NC loops and separately floating auxiliary/EOL wiring. Minimum-load contact reliability, DC inductive interruption and physical fit remain HOLD in the current selection register.

MOD1 is a mechanically supported external module assembly at the PCB-A landing, rather than a newly integrated discrete arm regulator. Installed PCB revision, mounting/terminal geometry, output droop, servo peaks and thermal capacity remain unverified. Supplier pages advertise8A/200W, but RS1884 recommends below5A for prolonged use and added cooling. At7.5V,5A is37.5W before margin;200W is not usable at this selected voltage/current. The project sustains a provisional below5A ceiling pending representative arm-current/thermal qualification.

[XLSEMI current IC datasheet](https://www.xlsemi.com/datasheet/XL4016-EN.pdf) describes the regulator IC, not the complete REES52 board. Its headline current capability does not qualify board copper, diode, inductor, terminal blocks or cooling. Built-in current limit is protection; adjustable constant-current operation is not established for the retained assembly. Do not substitute a two-trimmer CC/CV300W/9A board merely because it uses XL4016. In servo-supply service voltage is regulated; entering current limit would cause voltage droop, so a CC setting cannot replace peak-load sizing.

## Source conflict worth preserving

`docs/hardware/Component_specifications.md:408` contains an older suggested Bulgin MP0045/1E2-C described as12mm momentary/no-LED/SPST. It is not a current selection. [Bulgin's current exact-family description](https://www.bulgin.com/pdf/pdf.php?sku=MP0045%2F1E2%2FBL%2F012) identifies /1E2 as latching/ring-illuminated with double changeover contacts; [2025 switch catalogue](https://www.bulgin.com/products/media/import/attachments/Switches.pdf) gives16.2mm mounting. The literal old suffix was not verified. Do not procure it as a compatible Orin momentary switch; exact carrier and switch selection remain open. No source correction was authorized here.

## Local evidence and checks

- Loaded root AGENTS, AMR context/permissions/ownership, electrical role/skill, team/delegation/context handoff and collateral routing. Used `PCB/PCB_C_OPERATOR_PANEL_PLAN.md:30`, `PCB/PCB_CONTROL_ARCHITECTURE.md:39`, `PCB/PCB_A_ESTOP_SELECTION.md:3`, `PCB/PCB_A_INDIA_PARTS_SELECTION.md:246`, `PCB/PCB_A_CONNECTOR_PLAN.md:280`, `PCB/PCB_A_DEVICE_POWER_BUDGET.md:301` and `docs/hardware/Component_specifications.md:361` as current selection/status evidence.
- `git status --short --untracked-files=all`: inspected; extensive pre-existing modified/untracked work preserved.
- `python agent_harness/software/validate_context_memory.py`: FAIL, listed source snapshot drift across PCB/native/docs/skills. Relevant current design plans and role/skill were inspected directly; hashes were not changed. This is a stale-context result, not a circuit failure.
- `rg` / PowerShell source inspection and web exact-model/supplier checks: completed. No ERC/DRC, simulation, energized or motion tests are relevant to this report; none run.
- Next handoff: electrical/embedded/mechanical owners select main/reset/Orin exact parts after carrier/interface and panel geometry confirmation; identify the retained MOD1 board before any replacement purchase or footprint freeze. Coordinator can carry price allowances into a cost sheet with TBD costs kept visible.
