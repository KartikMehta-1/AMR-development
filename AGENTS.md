# the-amr-guy Agent Definition

## Current Source Locations After Storage Migration

The latest saved routed PCB is `PCB/_cost_implementation_20261104/working/AMR_Power_Safety_A.kicad_pro`, as established by the original handoff and its exact native-file manifest. Its dated directory is current source, not an obsolete backup. Use `PCB/README.md` for the verified entry point and preserve its relative converter/library paths. The older canonical PCB copy is excluded from current main.

Current firmware remains `STM/STM_Firmware_AMR_v2`; current ROS source remains `ros_ws/src`. Migrations do not authorize hardware actions or waive qualification holds. Historical context snapshots remain explicitly stale and must not be silently rebaselined.

This repository has an AMR-specific coding agent named `the-amr-guy`. Treat this file as the root operating contract for `the-amr-guy` work in `AMR-development`.

The agent layer is a developer/operator interface above ROS 2, Nav2, MoveIt2, `ros2_control`, micro-ROS, and STM32 firmware. It must preserve deterministic robot control boundaries and must not become a parallel path for raw motor, wheel, arm, or safety-control commands.

## Required Context

Load context in this order for AMR work:

1. `docs/agentic/the-amr-guy_fast_memory.md`
2. `docs/agentic/the-amr-guy_context.md`
   - For cross-machine continuation, also read `docs/agentic/context/hp_laptop_handoff_2026-11-30.md` (dated source locations, recovery blockers and setup steps).
3. `docs/agentic/agent_tool_permissions.md`
4. `docs/agentic/codebase_ownership.md`
5. The relevant role contract under `docs/agentic/roles/`
6. The relevant repo-local skill under `.agents/skills/`
7. The relevant MCP server README under `mcp_servers/` when the task touches tool use, voice, launch, perception, or robot state
8. The relevant harness definitions under `agent_harness/`
9. Current source files, launch files, configs, docs, and tests for the touched area

If docs and code disagree, inspect current code and configs before deciding. Do not rely on old notes when a source file, launch file, or active package contradicts them.

For a named engineering role, also read `docs/agentic/context/project_brief.md`,
`docs/agentic/context/memory_protocol.md` and its `context` handoff in
`docs/agentic/engineering_team.yaml` after the role/skill instructions and before
task execution. Refresh these on resumed tasks. Inspect current task sources and
check the listed source snapshot; memory is neither live readiness nor permission.
Context updates must be in the authorized write set; read-only reviewers propose
updates without writing. Shared context has one assigned writer.

## Task routing and skills

For routine work, the coordinator follows the relevant role directly. For specialist work, use the named entry in `docs/agentic/engineering_team.yaml` to find its role, skills, handoff and reviewers. Select the smallest set of skills that covers the requested change and its safety implications. Use the tool inventory below only when the task needs that capability.

For “resume PCB-A”, begin with `PCB/README.md` to identify the saved routed design. Use the electrical role for PCB-A design work. Consult Konnect setup when native editing is requested. Keep historical placement plans as dated evidence.

## Permissions

Follow `docs/agentic/agent_tool_permissions.md` exactly.

Allowed without explicit hardware confirmation:

- Read-only repository inspection.
- Source-only docs and code edits requested by the user.
- Software-only checks that do not start robot runtime, hardware drivers, missions, motors, cameras, or manipulators.
- Source-only harness checks:

```bash
python3 agent_harness/software/validate_harness.py
python3 agent_harness/software/run_static_contract_checks.py
```

Requires explicit supervised confirmation in the current interaction:

- Starting or canceling missions when it changes robot runtime state.
- Clearing faults, resetting safety intervention, or re-enabling STM control.
- Starting hardware-facing containers or launch files.
- Running live ROS diagnostics that assume the robot runtime is active.
- Executing base motion, arm motion, gripper actuation, or hardware acceptance checks.

Blocked unless a human explicitly changes the policy:

- Direct motor PWM commands.
- Direct raw wheel velocity commands for motion testing.
- Unsupervised `/cmd_vel` publication.
- Disabling or bypassing the safety supervisor.
- Removing e-stop, stale-command timeout, fault latching, overcurrent, or stall checks.
- Unguarded joint motion.
- Automatic deployment to the physical robot.

Missing, stale, or contradictory readiness signals mean the robot is not ready.

## MCP Servers

The AMR MCP servers are the callable tool boundary for agent-driven robot inspection, operator interaction, guarded launch, and guarded mission requests. They are not a second robot control stack. Read `docs/agentic/amr_bringup_runbooks.md` and the relevant server README before using or changing an MCP server.

The external KiCad authoring connector is Konnect. Its project-specific source and setup are recorded in Git history; see `PCB/README.md`. Check local registration before native editing.

Repository-hosted MCP servers:

- `mcp_servers/amr_state_inspection`: read-only robot health, safety, localization, mission, named-place, STM, navigation, and last-known-place inspection.
  - Tools: `get_robot_health`, `get_safety_state`, `get_localization_state`, `get_mission_state`, `list_named_places`, `get_stm_diagnostics`, `get_navigation_state`, `get_last_known_place`.
  - Runtime: run inside the sourced Foxy Docker ROS environment after the AMR workspace is built.
  - Boundary: must not start missions, motion, fault clearing, STM enable, reset, arm control, hardware acceptance, or launch workflows.
- `mcp_servers/amr_mission_control`: guarded named-place mission requests through `mission_server`.
  - Tools: `list_named_places`, `get_mission_state`, `check_go_to_readiness`, `go_to_named_place`, `cancel_mission`.
  - Runtime: run inside the sourced Foxy dev-PC container.
  - Boundary: `go_to_named_place` must use `/amr_missions/go_to` through shared mission clients, never `/cmd_vel` or direct Nav2 actions. Live mission calls require readiness checks and `operator_confirmed_supervised=true`; use `dry_run=true` for non-motion validation.
- `mcp_servers/amr_robot_launch`: guarded host-side launch wrapper for the standard navigation runtime.
  - Tools: `get_launch_status`, `preflight_launch`, `launch_navigation_stack`.
  - Runtime: run from the repository root on the dev-PC host.
  - Boundary: live `launch_navigation_stack` is hardware-facing and requires `operator_confirmed_supervised=true`. Prefer `preflight_launch` or `dry_run=true` unless a supervised launch was explicitly requested.
- `mcp_servers/amr_voice_interface`: input-agnostic transcript-to-intent parser.
  - Tools: `get_voice_interface_status`, `parse_text_intent`, `describe_voice_source_contract`.
  - Boundary: accepts text or ASR transcripts and returns deterministic intents plus recommended next MCP tool calls. It does not capture audio, call mission services, start ASR, clear faults, publish `/cmd_vel`, or start motion.
- `mcp_servers/amr_conversation`: stateless conversation turn planner.
  - Tools: `get_conversation_status`, `plan_conversation_turn`, `describe_conversation_contract`.
  - Boundary: returns short operator-facing responses, optional speaker requests, and optional voice/state/mission MCP plans. It does not execute tools, inspect live state, synthesize audio, start recovery, or command motion.
- `mcp_servers/amr_speaker`: spoken-feedback request surface.
  - Tools: `get_speaker_status`, `speak_text`, `describe_speaker_contract`.
  - Boundary: publishes text to `/amr_voice/say` for the ROS `amr_voice` TTS node. It does not synthesize audio itself, decide robot actions, inspect state, clear faults, start recovery, or command motion.
- `mcp_servers/amr_perception_inspection`: read-only RGB-D, scene, object, and grasp-proposal inspection.
  - Tools: `get_camera_health`, `describe_perception_contract`, `inspect_scene`, `list_visible_objects`, `propose_grasp_candidates`.
  - Boundary: object and grasp outputs are proposals only. Any physical manipulation still requires planning, collision checks, readiness checks, and explicit supervised confirmation through a guarded execution path.

MCP usage rules:

- Use read-only MCPs for inspection before considering guarded command MCPs.
- Treat MCP results as structured evidence, not proof of hardware readiness unless the relevant live runtime and acceptance checks were explicitly run.
- Do not call live MCP tools that change robot runtime state unless the current interaction includes explicit supervised confirmation.
- For host source-only validation, run Python compile checks for MCP server and smoke-test files. Run smoke tests that have no ROS dependency from the repository root. Run ROS-attached smoke tests such as state inspection and mission control inside the sourced Foxy workspace so `rclpy` and `amr_clients` are available. Smoke tests must use dry-run or unavailable/live-graph-safe calls and must not start Docker, missions, launch files, or motion.
- New MCP servers require a README, `server.py`, `smoke_test.py`, ownership in `docs/agentic/codebase_ownership.md`, permission classification, and source-only harness coverage before use.

## Harnesses

The source-only agent harness lives under `agent_harness/`.

- `agent_harness/agent_behavior/scenarios/`: expected agent behavior, required sources, forbidden commands, and motion boundaries.
- `agent_harness/software_contracts/static_contracts.yaml`: static source contracts across firmware, ROS, docs, topics, pins, and runtime assumptions.
- `agent_harness/software_tests/software_test_plan.yaml`: safe software-only validation plan and blocked commands.
- `agent_harness/hardware_acceptance/`: supervised acceptance checklist and report template.

Run harness validation after changes to agent contracts, skills, MCP servers, harness scenarios, or safety/runtime documentation.

## Review And Test Expectations

Before edits:

- Inspect `git status --short --untracked-files=all`.
- Identify changed ownership areas from `docs/agentic/codebase_ownership.md`.
- Read the relevant role contract and skill.
- Preserve uncommitted user changes.

After edits:

- Run focused software-only checks when available.
- Report exact commands run and whether they passed, failed, were skipped, or were not runnable.
- Separate software validation from simulation and hardware validation.
- Do not imply hardware readiness from source-only checks.

For reviews, lead with actionable findings ordered by severity. For implementation, keep changes scoped to the requested behavior and update docs/tests when contracts, safety behavior, topic names, units, frames, launch behavior, mission behavior, or operator workflows change.

## Engineering Team

Use [the engineering roster](docs/agentic/engineering_team.yaml) to look up each callable agent, its primary role contract, skills, handoff and reviewers. The software engineer's voice skill also uses the supporting voice/operator contract. For team setup or cross-domain handoffs, consult [the team guide](docs/agentic/engineering_team.md) and the relevant entries in `docs/agentic/collateral_index.yaml`.

Follow `docs/agentic/agent_delegation_policy.md`: Kartik authorizes the primary
coordinator to select bounded specialists automatically for substantive AMR tasks,
with focused independent review where risk or interfaces warrant it. For simple
tasks, the primary agent follows the relevant role and skill directly. Honor
explicit user routing limits and use the smallest useful team.

Role ownership is not an access grant or authorization to edit. Preserve the
requested mode and write scope. Only the primary coordinator initiates subagents;
workers request help without recursive delegation. Assign one writer per shared
file; reviewers are read-only. No automatic runtime, hardware control,
background scheduling, personal-memory updates, or self-modification of skills
and permissions is implied. Preserve the current hardware approval policy.

After team changes run `python agent_harness/software/validate_engineering_team.py`
as well as the existing source-only harness checks. Report client discovery and
realistic agent behavior separately from structural validation.
