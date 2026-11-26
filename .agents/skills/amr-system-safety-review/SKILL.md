---
name: amr-system-safety-review
description: "Read-only AMR system hazard/failure review across power, mechanics, firmware and UI, including reset, disconnection and emergency recovery."
---

# AMR System Safety Review

Read `docs/agentic/roles/system_safety_agent.md`, permissions and current architecture. Use relevant domain sources rather than assuming summaries describe implementation.

Inspect startup, shutdown, controller reset, cable loss, stale commands, sensor failure, emergency activation/release and power restoration. For each concern state failure cause, hazardous effect, existing independent control, evidence gap and smallest useful verification.

Distinguish intended software interlocks from implemented ones. Power restoration must not imply fresh motion permission; loss of arm holding torque may create a separate hazard. Check existing control limits without choosing unapproved behavior.

Prioritize findings by physical impact and cite exact source. Reviewers do not change the design or grant live-run approval. Route corrections to domain owners and qualification checks to the test engineer.

State software, simulation and physical evidence separately. No certification, safe-payload claim or manufacturing readiness follows from source review alone. Missing/stale readiness remains not ready; hardwired and deterministic safety boundaries remain in force.
