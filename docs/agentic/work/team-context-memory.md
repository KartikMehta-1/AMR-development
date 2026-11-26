# Engineering team context and memory setup

Date: 2026-10-08. Authorized by Kartik's request to give the engineering agents
overall project context and information needed for their roles.

## Scope and implementation

The coordinator owns this source-only setup. Writes are limited to repository
agent boot/configuration, context/handoff documents, related routing/tracker
entries and source-only validation definitions/scripts/tests. Existing native
CAD, KiCad, firmware and ROS implementation changes are preserved. No external
connections, personal Codex memory, global settings or permission policies are
changed. No specialists or robot/runtime tools are launched.

All 16 configured roles receive a shared project briefing, context protocol and
individual dated YAML handoff. Configs and the root contract require reading
them at task start/resume. Initial handoffs remain `orientation_only` with no
claimed specialist task/validation results. The notes cover role source routing,
carry-forward constraints, next tasks and unresolved questions; the canonical
designs/code remain in place.

The common briefing distinguishes approved PCB intent, dated schematic migration
evidence and pending firmware/Orin implementation. It also distinguishes the
historical Nano/Foxy baseline from Orin/Humble migration and fresh readiness.

The snapshot records saved byte identity for shared sources, role/skill/config
contracts and selected role implementation sources. Hash capture is not a claim
that every snapshotted source received a full engineering review. Native CAD and
other task-specific files still require current inspection. The validator does
not write, launch, automatically refresh notes or evaluate agent behavior.

## Validation commands

Use `C:/Users/Kartik/miniconda3/python.exe` on this host instead of `python3`.

```text
python agent_harness/software/validate_context_memory.py
python agent_harness/software/validate_engineering_team.py
python -m unittest discover -s agent_harness/software -p test_validate_*.py
python agent_harness/software/validate_harness.py
python agent_harness/software/run_static_contract_checks.py
python -m py_compile agent_harness/software/validate_context_memory.py agent_harness/software/test_validate_context_memory.py agent_harness/software/validate_engineering_team.py agent_harness/software/test_validate_engineering_team.py
git -c safe.directory=D:/Kartik/Projects/AMR diff --check
```

Validation results on 2026-10-08:

- Context check: PASS, 16 role handoffs and 103 listed source identities.
- Team check: PASS, 16 configs and 23 collateral entries.
- Combined context/team validator unit tests: PASS, 26 tests, including changed
  source identity, affected-role reporting, missing coverage, escaped references,
  role mismatch, evidence/status and boot-reference rejection cases.
- Harness definitions: PASS, 10 behavior scenario definitions. This is definition
  validation only, not actual agent compliance.
- Existing static contracts: PASS.
- Python syntax compilation for both validators and their tests: PASS.
- Git whitespace check: PASS; existing LF-to-CRLF warnings are informational.

Agent loading/behavior, simulation, ROS builds, native design qualification and
physical hardware acceptance were not run. The test scope is source-only context
infrastructure, not a new electrical or firmware design review.

## Next use and update rule

Run a bounded read-only PCB-A electrical review plus independent safety review
when Kartik requests that pilot. Verify named-role discovery and actual reading
of the shared briefing/role handoff in that session. These remain unverified by
source checks.

On later authorized work, include affected context files in the write set and
record evidence-backed handoffs. Read-only reviewers return proposed corrections.
Shared changes have one writer. Re-read changed sources and reconcile consumers
before refreshing their snapshot entries. No ongoing background work or unlimited
skill/policy self-modification is authorized by this setup.
