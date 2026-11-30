# AMR Engineering Team

This team develops the robot through scoped engineering tasks. Kartik owns product priorities, consequential design approvals and supervised hardware actions. `the-amr-guy` coordinates work; specialists own deliverables, not independent robot-control paths.

## Team setup and readiness

Use [the roster](engineering_team.yaml) as the skill directory. Look up the role, then choose the workflow that matches the requested outcome. Follow the exact skill path in that entry. All project skills live in `.agents/skills/`. Callable agents live in `.codex/agents/`.

| When the task is to… | Start with |
| --- | --- |
| Explain why localization or navigation failed | `amr-nav-debug` |
| Change Nav2 or safety-supervisor behavior | `amr-navigation-mission-safety-dev` |
| Change how a named-place mission starts, cancels or reports status | `amr-mission-runtime` |
| Diagnose a latched fault or decide whether guarded recovery is allowed | `amr-safety-recovery` |
| Verify a software change with a build or focused test | `amr-software-validation` |
| Plan or interpret a supervised physical test | `amr-hardware-acceptance` |

Agent files are task configurations, not continuously running employees or new sidebar chats. Models and reasoning inherit the calling session. These files do not change global settings, grant credentials, install tools, start robot services or schedule background work. Source validation is separate from verifying agent discovery in the desktop app and from evaluating their engineering performance.

Official configuration and skill references: [custom agents](https://learn.chatgpt.com/docs/agent-configuration/subagents), [skills](https://learn.chatgpt.com/docs/build-skills). If a client cannot select a custom agent, use the role-contract fallback below; do not claim that custom-agent routing was used.

## Roles and boundaries

| Callable name | Job | Boundary |
| --- | --- | --- |
| `amr-architect` | System architecture and coordination | Proposes cross-domain decisions; human approval governs consequential changes. |
| `amr-product-manager` | Scope, priorities and acceptance criteria | Does not invent user requirements or approve purchases. |
| `amr-systems-engineer` | Requirements, budgets, interfaces and verification | Separates proposed, approved, implemented and verified states. |
| `amr-mechanical-engineer` | CAD, mounts, enclosure and service access | Native CAD requires an available, validated CAD tool workflow. |
| `amr-electrical-engineer` | Power distribution, protection and PCB-A | PCB-B/C shared contracts require embedded/firmware consumers. |
| `amr-embedded-hardware-engineer` | MCU carrier, sensing and signal electronics | Does not own firmware or silently replace existing modules. |
| `amr-firmware-engineer` | STM firmware and low-level contracts | Source work is separate from flashing and physical tests. |
| `amr-ros-engineer` | ROS interfaces, controllers, description and TF | Mechanical geometry inputs require mechanical review. |
| `amr-navigation-engineer` | Localization, navigation, missions and runtime safety | Does not launch missions implicitly. |
| `amr-manipulation-engineer` | SO-101 drivers, MoveIt and guarded planning | Planning is not permission to execute. |
| `amr-perception-engineer` | RGB-D, frames, calibration and proposals | Perception never directly commands actuators. |
| `amr-software-engineer` | Operator UI, voice and application tooling | Calls shared mission/safety interfaces; no duplicate control stack. |
| `amr-runtime-engineer` | Containers, compute and deployment preparation | Build is not permission to launch or deploy to hardware. |
| `amr-test-engineer` | Tests and integration evidence | Software checks do not establish hardware readiness. |
| `amr-safety-reviewer` | Independent system failure and recovery review | Read-only; no safety certification or release authority. |
| `amr-code-reviewer` | Independent implementation review | Read-only; findings return to the implementation owner. |

The broad electrical/embedded split is power/load protection versus controller/signal electronics. Assign one writer to each PCB sheet or connector contract for a task. PCB-C mixes physical switches, signal conditioning and UI interfaces, so its ownership must be allocated at block level before edits.

## Calling a specialist

Use ordinary language in the AMR project:

- "Use amr-electrical-engineer to review PCB-A. Read-only; report findings and pending measurements."
- "Use amr-systems-engineer to reconcile the panel connector contract. Propose changes only."
- "Use amr-mechanical-engineer to assess PCB-C mounting from the current CAD assembly. Do not modify CAD yet."

Ordinary AMR requests follow the [selective delegation policy](agent_delegation_policy.md): handle simple tasks directly, select a specialist for substantive domain work and add focused review where risk or interfaces warrant it. No need to name a team every time. Explicit role choices or "handle this yourself" override the default within existing safety boundaries.

For example: "Review PCB-C, read-only, including electrical, mounting and safety conflicts." The coordinator selects only the roles needed to cover those questions.

This instructs the coordinator to use available subagent tools, selecting configured roles where the client supports them. If that selection is unavailable, load the named role and mapped skills into an ordinary subagent or the current session, disclose the fallback, and retain identical permissions. A request for a role does not require a separate user-owned chat. Create such chats only when explicitly requested.

Automatic routing does not expand the requested work. Reviews remain read-only, workers cannot recursively summon agents, and live robot commands still require explicit supervised confirmation. Roster reviewer lists are options, not mandatory teams.

## Task packets and interaction

For multi-domain or multi-session tasks, save a packet under `docs/agentic/work/<task-id>.md`. Small one-session tasks can carry it in the delegation message. The packet records:

1. Objective, user-authorized scope and mode: inspect, propose, implement or validate.
2. Lead agent, reviewers, exact write set, source paths and current revision/date.
3. Requirements, interface constraints, unknown inputs and acceptance checks.
4. Dependencies and handoffs; stop conditions and decisions needing Kartik.
5. Results: changes, exact checks, pass/fail/skipped, unresolved risks and next owner.

The coordinator distributes bounded packets. Specialists return evidence and handoffs; affected producers and consumers reconcile interface changes before implementation. The coordinator consolidates rather than treating a vote as proof. Reviewers report independently; they do not edit the implementer's files.

Parallel reads are normally safe. Parallel writes require non-overlapping files, or separately assigned worktrees and an integration step. Shared root schematics, pin maps, interface files and project trackers have one writer at a time. Pause on unexpected concurrent edits; never overwrite a teammate's or user's work. Agents must not recursively delegate or message unrelated chats merely because another agent requests it.

## Collaterals and access

Use `collateral_index.yaml` to find the canonical source, owner, evidence status and access needs. Keep native CAD, PCB, firmware and ROS sources in their current locations; do not reorganize existing files for this setup.

| Material | Location and rule |
| --- | --- |
| Product status | `docs/project/AMR_project.md`; PM proposes priorities, coordinator serializes cross-domain updates. |
| Architecture and interfaces | `docs/architecture/`, `docs/hardware/`, `PCB/` plans; follow named primary owners. |
| Native designs and code | `CAD/`, `PCB/`, `STM/STM_Firmware_AMR_v2/`, `ros_ws/src/`; inspect current source before older notes. |
| Task handoffs | `docs/agentic/work/<task-id>.md`; create only when a real task needs persistence. |
| Cross-domain decisions | `docs/agentic/decisions/<date>-<topic>.md`; status, alternatives, rationale, affected contracts, approval evidence and superseded decision. |
| Lessons | `docs/agentic/lessons/<date>-<topic>.md`; observation, evidence, reproduction, applicability, proposed correction, reviewer and disposition. |
| Test evidence | Existing domain review/build logs; harness reports in `agent_harness/reports/`; retain environment, time and source identity. |
| Datasheets and external assets | Index the primary URL or approved local path, exact model/revision and retrieval date. Do not copy credentials into documents. |

These ownership rules are instructions, not per-folder security controls. Actual access is bounded by the host sandbox, attached project folders and authenticated tool permissions. Agents may read relevant local files already accessible to the task. They must request missing external assets/access instead of guessing, exporting project files or opening new connections. Role configurations do not connect Inventor/Vault, suppliers, cloud storage, SSH or live ROS automatically. Read-only reviewer configurations are a preference and must still honor stricter live host policy.

Only relevant sources are loaded: common AMR orientation, role/skills, then task-specific index entries. An index entry does not prove freshness, tool availability or hardware readiness; verify the source and report unknowns. Attach additional folders or tools only through the normal user-approved product workflow. Keep secrets outside Git and outside agent packets.

## Project context and role memory

Every configured agent loads the common `context/project_brief.md`,
`context/memory_protocol.md` and its roster-mapped `context/roles/` handoff.
The shared briefing carries architecture and project direction; role handoffs
carry relevant source references, constraints, pending questions and task evidence.
Initial handoffs are orientation only; they do not imply a domain review has run.

At task start/resume, read the context and current sources and check
`python agent_harness/software/validate_context_memory.py`. Listed source hashes
detect changes, not engineering correctness or live readiness. Reconcile changes
before acknowledging a new snapshot. Within an authorized maintenance write set,
record task results in the affected handoff; serialize shared edits through the
coordinator. Read-only reviewers propose corrections instead of writing them.

There is no automatic background synchronization, private memory silo or model
training. The loading instructions and fallback work with ordinary repository
files. Client discovery and actual context consumption need a real pilot task.

## Skills and continued development

Skill instructions encode repeatable workflows, not professional credentials. Existing skills are reused; new electrical, mechanical, systems, product, UI, safety and coordination workflows are initial versions needing real task evidence.

For an approved skill improvement:

1. Capture a demonstrated failure or repeated workflow with raw evidence and its applicability limits.
2. The domain owner proposes the smallest correction using Skill Creator; avoid copying a whole manual or adding generic rules.
3. Add a reproducible check or a realistic behavior scenario, including a case where the skill should not trigger.
4. The reviewer checks scope and unchanged safety/permission boundaries; the test owner runs focused source-only checks.
5. Land the reviewed change within authorized scope and record evidence in the task/lesson. Track versions through Git; do not auto-commit or publish.

Agents may suggest lessons on ordinary tasks. Saving or changing skills, role contracts, permissions or personal memory requires authorization for that maintenance scope. This setup authorizes the initial team files, not unlimited future self-modification. Nothing runs periodically unless Kartik requests an automation. Durable improvement is reviewed documents, tests and skills, not automatic model retraining or a private agent memory silo.

## First use and validation

Run `python agent_harness/software/validate_engineering_team.py`, existing harness checks and skill validators after team changes. For a routing pilot, ask the electrical role to identify the current PCB-A project from its handoff. For an electrical safety review, include the independent safety reviewer and tie findings to the exact design revision reviewed.

Observe whether the client discovers named agent files and new skills in a fresh AMR session. A restart/new session may be needed. If unsupported, the documented role-file fallback remains usable without changing global configuration. Record the first real handoff and review outcomes before expanding automation.
