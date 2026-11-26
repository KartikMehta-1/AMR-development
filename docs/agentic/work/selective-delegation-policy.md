# AMR selective delegation policy implementation

Date: 2026-10-08. Human authority: Kartik requested a policy balancing specialist results with token efficiency and direct handling of simple tasks. Mode: source-only policy/skill/config maintenance and validation. No engineering/native design changes or hardware actions authorized.

## Scope and ownership

Primary coordinator is the sole writer. An independent code-review worker uses the role-contract fallback because this collaboration tool cannot select a custom agent definition. The worker is read-only and cannot delegate further.

Changed areas:

- Canonical policy, root operating contract, team handbook/roster/index and ownership routing.
- Fast/deeper context, shared briefing/protocol and all 16 agent boot instructions.
- Coordination skill, routing validator and four new negative regression tests.
- Five behavior scenario definitions, architect handoff and reviewed source snapshot.

Existing dirty PCB/CAD, firmware, ROS and hardware plans are preserved. The initial context check passed with 16 handoffs and 103 source identities. Only reviewed routing source identities will be refreshed; baseline hardware/code identities stay unchanged.

## Policy decisions

Simple low-risk work stays with the primary agent following the relevant role/skill. Substantive domain work gets one specialist. Consequential safety/shared interfaces get focused independent review. Larger teams require distinct deliverables. User routing limits remain authoritative within existing safety rules.

Packets use concise sources and role memory rather than full-history duplication. Models inherit session settings. Workers cannot recursively spawn agents. Review and diagnosis modes do not authorize repairs. Hardware permissions, background-work restrictions and skill/personal-memory maintenance authority are unchanged.

## Validation commands and evidence

On this Windows host, `python` below means `C:/Users/Kartik/miniconda3/python.exe`.

```text
python agent_harness/software/validate_engineering_team.py
python agent_harness/software/validate_context_memory.py
python -m unittest discover -s agent_harness/software -p test_validate_*.py
python agent_harness/software/validate_harness.py
python agent_harness/software/run_static_contract_checks.py
python -m py_compile agent_harness/software/validate_engineering_team.py agent_harness/software/test_validate_engineering_team.py agent_harness/software/test_validate_context_memory.py
python C:/Users/Kartik/.codex/skills/.system/skill-creator/scripts/quick_validate.py .agents/skills/amr-team-coordination
git -c safe.directory=D:/Kartik/Projects/AMR diff --check
```

Intermediate checks: team references PASS (16 configs, 24 collateral entries), harness definitions PASS (15 scenarios), existing static contracts PASS, skill format PASS, Python syntax PASS and whitespace PASS. Initial combined unit tests had two expected context-consistency failures while the reviewed source snapshot was pending refresh; the other 28 tests passed.

Final results:

- Context references/freshness: PASS, 16 handoffs and 105 saved source identities. The original 103-entry snapshot was refreshed only for reviewed routing sources; policy and handbook coverage were added.
- Team structure: PASS, all 16 configuration policy links and 24 collateral entries.
- Combined unit tests: PASS, 30 tests. Two context tests initially assumed the architect was still orientation-only; their fixtures now explicitly set the state being tested.
- Harness definitions: PASS, 15 scenarios; existing static contracts and coordination skill format: PASS.
- Syntax and Git whitespace: PASS; existing line-ending warnings are informational.
- Independent read-only policy review: no actionable findings. Six hypothetical prompts covered simple explanation, PCB review, firmware safety implementation, explicit direct handling, recursive worker request and unapproved live enable diagnosis. Expected routes preserve modes and safety gates.

Behavior scenario definitions and hypothetical instruction evaluations are not executed engineering tests. Custom-agent discovery, future compliance, actual token savings, simulation and hardware acceptance remain unverified. No PCB, firmware, ROS runtime or hardware work was performed.

## Next use

Apply the policy to the next substantive AMR task. For a PCB-A review, use electrical plus focused safety review, read-only, without changing schematic files. Observe distinct actionable findings, available total usage and rework before changing team size. No periodic automation or ongoing self-modification is created.
