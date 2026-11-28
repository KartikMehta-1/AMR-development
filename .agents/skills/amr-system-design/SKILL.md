---
name: amr-system-design
description: "Develop AMR requirements, architecture trade-offs, engineering budgets and subsystem interface/verification contracts."
---

# AMR System Design

Read `docs/agentic/roles/systems_engineer_agent.md`; for architecture decisions also read `docs/agentic/roles/system_architect_agent.md`. Consult the collateral index and current source for affected domains.

Start from approved user needs. Identify operating modes, loads and failure/recovery cases. Separate requirements, assumptions, proposed values, implemented behavior and verified evidence.

For budgets retain units, source/model, operating range, worst-case/peak assumptions and margin rationale. Do not size electrical or mechanical hardware from nominal values alone. Unknown measurements remain unknown.

For interfaces name producer, consumer, connector/pin or topic, polarity, units/frame, supply/logic range, timing, reset/disconnect behavior and verification method as applicable. Link canonical pin/connector/message files rather than duplicating them.

Compare design intent against current schematic/code. Emergency power restoration does not mean motion enable; UI requests require controller enforcement and acknowledgement. Coordinate all affected owners before changing shared contracts.

Deliver trade-offs and requirement-to-check coverage. Escalate conflicting inputs and consequential choices; do not declare hardware readiness from documents.
