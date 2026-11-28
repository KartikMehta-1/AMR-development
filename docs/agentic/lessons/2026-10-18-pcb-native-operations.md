# PCB-A: preservation and efficient handoffs

Observed through 2026-10-18. Reusable scope: the tested operation/backend, not all
future versions. Coordinator-recorded lesson under Kartik's current maintenance
authorization; no permission or native-tool change.

| Observation | Reusable correction | Evidence |
| --- | --- | --- |
| Automatic L-shaped connection joined an unintended pin while reporting success. | Explicit wires; compare complete exported net membership. Keep `connect_pins` quarantined until a qualified repair. | Installed Konnect SETUP.md; PCB integration packets. |
| Seven live moves preserved geometry yet dropped footprint unit/pin maps. | Check native metadata beyond pad geometry; qualify operation preservation before canonical use. | `docs/agentic/work/pcb-a-layout-phase1-20261017.md` |
| Metadata cleanup and library refresh have different identity effects; refresh trials regenerated pad IDs. | Keep safe metadata work independent; no blanket refresh to remove warnings. Preserve TP1-TP20 position exclusions. | `docs/agentic/work/pcb-a-library-partnumber-cleanup-20261014.md` |
| Passing ERC missed collisions and confusing label islands. | Separate visual gate; wire local functional chains and re-render final repairs. | Electrical schematic-readability reference; converter integration packet. |
| Long full IPC snapshots were repeatedly collected; source bytes can establish reuse boundaries. | Full baseline/milestone coverage, targeted intermediate readbacks and offline comparisons; exact dependency/tool-bound reuse. | Phase1 copy/main readbacks and raw byte identity. |
| Latest accepted result was recorded in chat/evidence but final headlines stayed blocked after Escape stopped UI. | Write a current saved checkpoint before optional closeout; preserve historical ledger separately and name pending settings-close checks. | Phase1 task, `native-main-verification.json`, final independent reviewer message in this thread. |
| Default widths and provisional budgets could be mistaken for qualified limits. | Derive stackup/current/drop/thermal rules; separate 4.60A allocation, nominal6A protection and8A converter reserve. | `PCB/PCB_A_ROUTING_CONSTRAINTS.md` |

Regression coverage now consists of the two named behavior scenarios in
`agent_harness/agent_behavior/scenarios/` and the operating checklist at
`agent_harness/pcb_design/README.md`. These are structurally checked guidance,
not executable proof of native preservation or agent behavior. Existing task-local
qualification tests remain at their evidence locations. A future executable PCB
evidence validator must test rejection of these failures before claiming coverage.
