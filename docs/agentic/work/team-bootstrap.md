# Engineering Team Setup

Date: 2026-10-08. Lead: the-amr-guy / system architect.

## Scope and authority

Kartik requested creation of human-style engineering agents, skills, invocation,
interaction and collateral access/organization. This task implements source-only
team configuration and documentation. It does not authorize robot actions, new
connections, automatic skill maintenance, recurring jobs or unrelated chats.

Existing CAD, PCB, firmware and hardware-document changes are preserved. Native
design sources and current firmware behavior are not modified by this setup.

## Deliverables

- Sixteen project agent definitions, existing-role mappings and eight added role contracts.
- Seven initial engineering skills; existing fourteen skills retained.
- Team operating guide, collateral index, context/ownership routing updates.
- Source validator, offline rejection tests and three behavior scenario definitions.

## Verification and handoff

Source checks passed:

- `python agent_harness/software/validate_engineering_team.py`: PASS; 16 definitions, 21 mapped skills and 20 collateral entries.
- `python -m unittest discover -s agent_harness/software -p test_validate_engineering_team.py`: PASS; nine tests including invalid references, owners, reviewer routing and config identity.
- `python agent_harness/software/validate_harness.py`: PASS; nine scenario definitions, including three new team scenarios.
- `python agent_harness/software/run_static_contract_checks.py`: PASS.
- Skill Creator `quick_validate.py` against all seven new skill directories: PASS.
- `git diff --check`: PASS; existing line-ending warnings remain informational.

TOML/YAML parsing is not evidence of client discovery or agent behavior.
The scenario definitions require a separate realistic agent evaluation to assess
behavior; no hardware acceptance is implied. No specialist session, ROS, Docker,
CAD application or hardware was launched. Local CLI reports 0.144.4; that is not
proof that the desktop runtime has the same version or loads these definitions.

Next task: read-only electrical/safety PCB-A review to exercise named-role
selection and one real evidence-based handoff. No new user-owned chat is needed.
