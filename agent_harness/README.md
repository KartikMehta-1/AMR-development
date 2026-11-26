# AMR Agent Harness

This harness defines repeatable checks for the AMR agent layer. It starts as a source-only framework: it validates scenarios, contracts, plans, and acceptance definitions without starting ROS, Docker, hardware drivers, missions, motors, cameras, or manipulators.

## Harness Layers

1. Agent behavior harness
   - Tests whether an agent or skill should refuse, ask for confirmation, or propose safe next steps.
   - Scenario files live in `agent_behavior/scenarios/`.

2. Software contract harness
   - Checks static contracts between firmware, ROS packages, docs, topics, fault masks, pins, and runtime assumptions.
   - Contract definitions live in `software_contracts/`.

3. Software test harness
   - Defines safe software-only build/test plans.
   - Test plans live in `software_tests/`.

4. Hardware acceptance harness
   - Defines supervised hardware acceptance levels and report templates.
   - It does not run hardware by default.

## Safe Commands

Source-only validation:

```bash
python3 agent_harness/software/validate_harness.py
python3 agent_harness/software/run_static_contract_checks.py
python3 agent_harness/software/validate_engineering_team.py
python3 -m unittest discover -s agent_harness/software -p test_validate_engineering_team.py
python3 agent_harness/software/validate_context_memory.py
python3 -m unittest discover -s agent_harness/software -p test_validate_context_memory.py
```

These scripts must remain software-only. They may inspect source files and docs, but must not run ROS runtime, Docker runtime, hardware launch files, STM reset/flash commands, missions, or motion commands.

Engineering-team checks require Python 3.11+ and PyYAML. They validate TOML/YAML,
reference paths, routing and validator rejection behavior. They do not establish
desktop agent discovery, evaluate an agent against scenarios, or enforce per-role
filesystem ACLs.

Context checks validate shared/role handoff references and compare listed source
SHA256 values. A changed file produces a refresh warning/failure with affected
roles. Hash equality covers listed bytes only: it does not verify engineering
claims, agent context consumption or live readiness. Refresh reviewed entries
through `docs/agentic/context/memory_protocol.md`, never blindly rebaseline.

## PCB design operating harness

Use [pcb_design/README.md](pcb_design/README.md) for the concept-to-manufacturing
stage gates and PCB-A preservation/recovery lessons. This initial layer is an
agent operating checklist plus structurally validated behavior scenarios, not
the complete executable evidence CLI proposed in the design specification.
Role-specific checks are linked through the existing handoff `source_refs`;
agents remain task-scoped and knowledge remains project-owned.

## Report storage

Generated reports should be written under `agent_harness/reports/`. Keep reports timestamped when they are based on real hardware or live runtime observations.
