# AMR continuity handoff for the HP laptop

Prepared 2026-11-30 against main commit `b95c4019aa789dadf727161b175be3c8550781b5`.

## Purpose and coverage

This is a portable, reviewed AMR development handoff. Read it alongside the existing project memory and current sources when continuing on another machine. It preserves recent storage decisions, source locations, unresolved work and setup dependencies. It is not a complete transcript export or an import of Codex's personal memory database.

The repository is public. Raw Codex sessions, machine-wide memory, account configuration, credentials, private-network connection details and unrelated project conversations are excluded. Original local history is preserved. No source files are deleted by this handoff.

## Start a new Codex task

Read the root [AGENTS.md](../../../AGENTS.md), then follow its Required Context order. Read this handoff after the fast memory and full context. The existing shared briefing and role-specific handoffs remain authoritative for domain orientation; inspect current code, native files and task-specific evidence before implementing anything.

Suggested opening prompt on the HP laptop:

> Continue AMR development in this repository. Read AGENTS.md and its Required Context, including docs/agentic/context/hp_laptop_handoff_2026-11-30.md. Inspect Git status and the current sources for the task. Report known context-freshness and dependency blockers before relying on old checkpoints. Keep this session source-only unless I explicitly authorize supervised hardware work.

A Git clone supplies these repository documents and role/skill definitions. It does not recreate old Codex chats in the sidebar, authenticate services, install global skills/MCP binaries, or copy personal Codex memory.

## Context map

- [Fast memory](../the-amr-guy_fast_memory.md): system overview, firmware/ROS interfaces, prior runtime checkpoints and safety boundaries.
- [Full project context](../the-amr-guy_context.md): detailed engineering continuity.
- [Shared briefing](project_brief.md) and [memory protocol](memory_protocol.md): approved intent versus implementation, source freshness and context maintenance.
- [Engineering roster](../engineering_team.yaml): sixteen roles, role handoffs, skills and sources.
- [Engineering team guide](../engineering_team.md), [ownership](../codebase_ownership.md) and [tool permissions](../agent_tool_permissions.md).
- [Canonical project tracker](../../project/AMR_project.md): development history and milestones. The root AMR_project.md.backup is historical.
- [Bring-up runbooks](../amr_bringup_runbooks.md) and [MCP validation checkpoint](../mcp_validation_2026-05-30.md): environment-specific operating evidence, not current readiness.
- [Migration records](../../migrations/2026-11-28-agentic-control.md) and [Codex configuration scope](../../migrations/2026-11-28-codex-config.md): what moved and what remains machine-local.

Repo-local roles are under `.codex/agents/`; established skills are under `.codex/skills/`, with newer engineering skills under `.agents/skills/`. Runtime MCP source is under `mcp_servers/`; source-only checks are under `agent_harness/`. These definitions do not establish that any particular client has discovered or executed them.

## Current engineering baseline

The AMR is a differential-drive base with one mounted SO-101 manipulator. Keep the Nucleo-F401RE, Cytron MDD20A and converter modules as the carrier-first board direction unless a reviewed task changes it.

The validated historical fallback is the NUC plus Jetson Nano/Foxy profile. Orin NX/Humble is the active migration and mounted bring-up profile. Supervised floor acceptance remains distinct from bench bring-up. SO-101 physical joint limits, calibration and collision constraints need their own current evidence.

Active sources:

- Firmware: `STM/STM_Firmware_AMR_v2`.
- ROS: `ros_ws/src`.
- Latest saved routed PCB-A project: `PCB/_cost_implementation_20261104/working/AMR_Power_Safety_A.kicad_pro`.
- Related converter drafts/libraries: `PCB/AMR_USB_Converter` and `PCB/AMR_Orin_Converter`.
- CAD and manipulator assets: `CAD/` and `SO101/`.

Read [PCB/README.md](../../../PCB/README.md) before choosing a board source. The dated working directory is current source; the older similarly named canonical board is not the continuation target. Preserve relative library/converter paths. The original laptop handoff commit is `7299c76f633c3a4585887e20a6eff3e21c9a2408`; the old LAPTOP_HANDOFF.md is historical and is absent from current main, although older tracker entries still link to it.

The [97-file PCB transfer manifest](../../project/pcb_a_transfer_manifest_20261126.json) records the native handoff baseline. Migration verified the saved board SHA-256 as `16c8762f832202b746ecf5ccd4e2363bc0c849039a039d4099624c0fdae56dbf`. A matching hash establishes file identity, not electrical or manufacturing approval.

## Recent decisions and unfinished work

### PCB and operator interfaces

PCB-A is power entry/distribution/protection and monitoring; PCB-B is the STM/motor interface carrier; PCB-C is the operator panel. The shared briefing records approved panel intent: main ON/OFF, emergency mushroom, recessed STM reset and momentary Orin graceful power control; drive/arm Enable and Disable are UI functions.

Approved intent permits actuator-power restoration when the emergency mushroom is released while keeping motion permission disabled until a fresh UI Enable. The shared briefing explicitly says that the new permission/restoration architecture is not yet implemented and validated in firmware and Orin software, and that firmware updates were deferred until board design. Do not treat approved architecture as implemented behavior.

Continue user-led PCB placement/routing from the saved working project. Resolve the detailed display/UI, controls, mounting and harness allocation against current engineering sources before freezing connectors. A previously discussed combination of J8/J9 was a proposal, not an implementation instruction. Continue power, thermal, startup, fuse, connector, harness and physical-fit qualification; earlier review/migration success did not release the board for fabrication.

Emergency-status conditioning, boot/reset GPIO defaults, controller-loss behavior and STM-to-Orin acknowledgement/stale-permission handling remain explicit interface work. Read current native schematics and consumers before deciding pin allocations.

### Firmware reproducibility

The [STM baseline record](../../migrations/2026-11-28-embedded-firmware.md) preserves micro-ROS submodule revision `231fb1cf15f45f8752f0399147707d2021236648`. That revision was unavailable in the configured upstream and available local Git objects during migration.

A clean dependency checkout and firmware build remain unverified. Do not silently substitute the different revision from a duplicate source tree. Compare the Jetson's working firmware and dependency provenance when it becomes reachable; preserve the existing recovery copies until that is resolved. The baseline includes the CubeMX IOC and omits CubeIDE .project/.cproject descriptors.

### Context freshness

The [agentic migration record](../../migrations/2026-11-28-agentic-control.md) carries forward 24 stale source snapshot hashes and two context-memory test failures from the source handoff. These are historical recorded results; run the checks again to obtain current results.

Do not rebaseline snapshot hashes merely to clear warnings. Review changed sources and affected consumers first, following the memory protocol. This handoff does not change the recorded snapshots or claim that the engineering content has been requalified.

## Storage and migration decisions

The November 28 migration consolidated PCB, CAD, ROS, SO-101, agentic-control source, project Codex configuration and the STM baseline onto main. Current source records are in `docs/migrations/` and `PCB/README.md`.

The completed non-firmware source groups were removed from the old local/Drive copies after verification. STM recovery copies were kept pending the Jetson comparison. An old local AMR folder containing mainly STM trees therefore need not represent the full repository. Inspect sparse-checkout settings and origin/main before concluding that context or CAD has been lost.

Keep the working Git checkout outside Google Drive. Use Git/Git LFS for tracked development assets. Machine-wide Codex configuration and authentication were excluded from the repository migration.

## HP laptop setup

For a fresh checkout with Git and Git LFS installed:

```powershell
git lfs install
git clone https://github.com/KartikMehta-1/AMR-development.git
Set-Location AMR-development
git lfs pull
git status --short
```

For an existing checkout, inspect status/branch/remotes first; fetch and integrate changes without overwriting local work. If sparse checkout hides the documents, explicitly include the required paths or disable sparse checkout after checking local changes.

Read the STM dependency caveat before recursively initializing submodules. A submodule failure at the recorded missing revision is an unresolved recovery item, not permission to reset it to an arbitrary upstream revision.

Install KiCad 10 for PCB work. PCB/README.md documents remaining KiCad 9 stock-library paths and mixed KICAD9/KICAD10 model variables; remap installed stock libraries explicitly. Use the [portable AMR Konnect build/setup guide](../../../tools/konnect/README.md), including archive hash verification and the read-only stdio discovery check. This source includes the AMR identity/custom-pad repairs; do not assume an arbitrary stock Konnect build is equivalent. Install other required engineering tools and global skills on HP separately. Configure local Konnect/KiCad MCP executables using HP paths; do not copy absolute executable paths or account material blindly. Preserve the source setup's disabled `connect_pins` tool pending review: its recorded automatic L-routing issue requires explicit wire segments and independent netlist verification.

The source-machine audit found Konnect and KiCad MCP tools exposed; GPT Researcher responded but lacked provider keys. Inventor CSX, BRAD-X and Azure CLI executables were installed on the source machine. Those observations say nothing about HP installations or authentication.

## First source-only checks

With Python 3.11+ and required dependencies, including PyYAML, available, follow the repository instructions and run:

```powershell
python agent_harness/software/validate_harness.py
python agent_harness/software/run_static_contract_checks.py
python agent_harness/software/validate_engineering_team.py
python agent_harness/software/validate_context_memory.py
```

Record actual pass/fail/unavailable results. Expect to investigate the known freshness debt; do not hide failures by refreshing hashes without review. ROS-attached checks require their documented sourced runtime and are not interchangeable with host checks.

Migration, cloning, source-only checks and historical hardware evidence do not authorize live launch, flashing, motion, fault clearing or controller re-enable. Follow the existing permissions and obtain current supervised hardware authorization for those operations.

## Coverage limits

This handoff consolidates the existing repository context and recent AMR-specific migration/review carry-forward notes. It does not claim to summarize every message in every historical chat. Project-root association alone is not sufficient to publish a conversation: the local inventory also associated unrelated conversations and automated reviews with AMR.

To recover older detailed evidence, consult the canonical tracker, domain records, Git history and original local Codex conversations. Transfer full chat history separately through a private, reviewed process if sidebar continuity is needed. No personal memory store or raw transcript is published by this change.
