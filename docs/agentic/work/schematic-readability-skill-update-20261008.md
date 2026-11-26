# Schematic-readability review skill improvement

2026-10-08: Kartik requested review-skill improvements for readable schematics,
without overlapping text/symbols, with neat wires and clear overall sheets.

Updated the existing electrical and code-review skills and their role contracts;
no new agent, runtime permission, schematic edit or automatic repair authority.
Shared criteria live in
`.agents/skills/amr-electrical-pcb-design/references/schematic-readability.md`.
They require current rendered-page inspection and separate electrical/visual
results, concrete located findings, and final re-render/net preservation after
authorized cosmetic repairs. All-sheet claims require all-sheet coverage.

Added behavior scenario
`agent_harness/agent_behavior/scenarios/schematic_readability_separate_gate.yaml`:
clean ERC with an overlapping LED field and clipped connector note must produce
visual findings, not overall acceptance; the review agent remains read-only.

## Validation

Executed from the repository root with
`C:/Users/Kartik/miniconda3/python.exe` as Python:

```text
python C:/Users/Kartik/.codex/skills/.system/skill-creator/scripts/quick_validate.py .agents/skills/amr-electrical-pcb-design
python C:/Users/Kartik/.codex/skills/.system/skill-creator/scripts/quick_validate.py .codex/skills/amr-code-review
python agent_harness/software/validate_harness.py
python agent_harness/software/run_static_contract_checks.py
python agent_harness/software/validate_engineering_team.py
git diff --check
```

All PASS: both skill validators, 16 harness scenarios, static contracts,
engineering-team structure/references (16 agents) and diff whitespace check.
Git reports only existing Windows LF/CRLF conversion warnings.
These are structural checks, not executed reviewer behavior or proof that the
current eight schematic pages satisfy the new visual gate. No robot/hardware
processes, firmware changes, native schematic repair or personal-memory writes.
Existing role-context snapshots remain stale from earlier source updates;
no blind hash refresh performed. Future reviews must load current skills/sources.

Next: apply this gate to the next requested PCB review, report located defects
and let the authorized writer repair them while preserving electrical identity.
