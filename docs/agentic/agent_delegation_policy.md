# AMR selective agent delegation policy

Approved by Kartik's 2026-10-08 request: use specialists for better results with optimized token usage, while the primary agent handles simpler tasks. Optimize useful, verified engineering output per total effort, not team size or token count at the expense of safety.

## Automatic routing

The primary coordinator has standing authorization to delegate bounded parts of user-requested AMR tasks. Kartik need not name roles or approve delegation every time. This changes who performs the work, not the requested mode, write scope or hardware permissions.

| Task | Default route |
| --- | --- |
| Explanation, known-source lookup, small low-risk edit or focused check | Primary agent follows the relevant role and skill directly. |
| Substantial domain review, design, implementation or diagnosis | One specialist lead; primary agent integrates the result. |
| Consequential safety or shared-interface work | Lead plus a focused independent reviewer or affected producer/consumer specialist. |
| Several genuinely independent deliverables | A bounded team with distinct questions and non-overlapping write sets. |

Substantial work involves significant domain analysis, several sources or engineering trade-offs, not merely mentioning a specialist's subject. Explaining an emergency stop differs from changing its circuit. Use independent review for changes or substantial reviews affecting actuator power, motion permission, safety recovery, electrical protection or similarly consequential interfaces.

Usually use one lead and, where warranted, one reviewer. Add roles only for distinct deliverables, risks or interfaces needing extra coverage. Roster reviewer lists are candidates, not mandatory teams. Product management addresses scope, priorities and acceptance decisions; it is not a gate on every engineering question.

Examples: explain Q1 directly; review PCB-A with electrical plus independent safety review; change firmware fault handling with firmware plus focused safety/consumer review. Do not summon the entire roster.

## Authority and user choices

Honor "handle this yourself," named-role limits, "review only" and stated effort limits. If important independent review is omitted, disclose the gap and do not claim release or hardware readiness. Ask only when ambiguity changes the outcome materially or new authority is required.

A review permits inspection and findings, not repairs; diagnosis does not automatically permit implementation. Ownership is not permission to edit. Delegation never authorizes flashing, hardware launch, missions, motion, fault clearing, controller re-enable, bypassing safeguards, purchases, publishing, unrelated chat messages or background work. Follow `agent_tool_permissions.md` and current supervised-confirmation requirements.

Only the primary coordinator initiates subagents. Workers, including an architect assigned as a worker, request help from the coordinator instead of recursively spawning a team.

## Context and handoff

### Persistent roles, task-scoped agents (2026-10-18)

Kartik approved persistent role knowledge with agents created for bounded work.
Role TOMLs, roster-mapped skills and repository handoffs persist; a spawned
worker is not an always-running employee and does not independently train itself.
Use a fresh focused context (`fork_turns="none"` where supported) for a new
independent task or reviewer. Reuse a suitable existing worker for related
follow-ups/fixes; refresh changed sources rather than replay the whole transcript.

Each dispatch identifies role, objective, mode/write set, canonical sources and
their current identity, required skills, relevant role handoff/domain checklist,
held invariants, acceptance checks and what concise output to return. Do not
load every role's memory or spawn the whole roster for a narrow task. A reused
worker's context is helpful, not the durable source of project truth.

Specialists may have distinct skills and domain harnesses when evidence justifies
them. Map skills through the existing roster; link domain harnesses/lessons from
the role handoff's `source_refs` and carry-forward notes. Prefer a focused reference
or check in an existing skill/harness over duplicating a full workflow. These are
shared project files with domain ownership, not inaccessible private memory silos.

Kartik's 2026-10-18 instruction also authorizes small, source-only improvements
to AMR role skills, handoffs and domain harnesses when directly supported by task
evidence. Capture demonstrated defects or inefficiencies, add the smallest relevant
regression/check/scenario, obtain focused review and update the affected project
workflow/handoff. Record evidence, scope, validation and applicability. If no
executable check exists, label the scenario as guidance rather than claiming
behavior was tested. Routine improvements inside these bounds need no repeated
maintenance question; record the exact write set for each task. This is not
authority for arbitrary unrelated rewrites, safety/permission or consequential
architecture changes, tool development/installation, global config or personal
memory updates. Those still require their own authority.

At completion, the primary consolidates approved decisions, actual implementation,
checks, open holds and the next action into canonical sources and the affected
handoff within scope. Reviewers propose updates without writing. Keep detailed
evidence at its existing location. No automatic background synchronization,
scheduling or new action authority is implied.

Read mandatory AMR context in order, the relevant role contract and selected skills completely. Load the shared briefing, that role's handoff and current task sources. Memory is orientation and dated evidence, not authority or live readiness. Check freshness and reconcile changed sources before relying on old conclusions.

Give each worker a bounded packet:

- Objective, deliverable, named role and required skill paths.
- User-authorized mode and exact write set or read-only boundary.
- Canonical source paths, current source identity and relevant approved decisions.
- Dependencies, focused checks, stop conditions and decisions needing Kartik.

Use the delegation message for small one-session work; save a packet for substantial or multi-session work. Prefer concise source pointers over full-history forks, all role memories or whole tool logs. Reuse an existing worker when its context remains suitable.

Select the configured role where supported. Otherwise instruct an ordinary subagent to load the mapped role and skills and disclose that fallback. If delegation is unavailable, follow the role directly, disclose missing independent review and keep risky conclusions provisional. Role names and skills are not credentials or proof of competence.

## Efficient execution and review

Briefly announce the selected route and why. Inherit session model and reasoning unless the user or applicable configuration authorizes otherwise. Do not invent a numeric token budget.

Parallelize independent reads and separate deliverables. Assign one writer per shared file; serialize root schematics, connectors, pin maps, shared interfaces and trackers. Preserve existing changes; stop on unexpected overlap.

Workers return concise findings with severity, source evidence, checks and unknowns. Reviewers address a different question or failure surface rather than repeat the whole lead task. Verify consequential findings against current source; reuse completed checks when source and environment identity are unchanged. Repeat work only when independence, conflicts or changed sources justify it. Integrate once: agreement is not proof, and reviews must not become an endless chain.

Stop when requested acceptance checks are met or new authority is needed. Separate source-only, simulation and supervised hardware evidence. Do not expand implementation merely because a reviewer suggested an improvement.

## Learning and evaluation

Within an authorized context-maintenance write set, save material decisions, evidence, pending work and affected consumers in canonical documents and role handoffs. Read-only reviewers propose updates. Keep detailed engineering material at its existing source. Do not silently rewrite stale hashes, skills, permissions or personal memory; those require maintenance authority.

Evaluate real tasks using available usage data, elapsed time, distinct actionable findings and rework or missed defects. Do not fabricate per-agent usage or guarantee savings. Structural checks validate references, not agent behavior or engineering correctness. Adjust policy through reviewed changes supported by task evidence.

This is the AMR project's routing convention. OpenAI's [subagent documentation](https://learn.chatgpt.com/docs/agent-configuration/subagents) describes instruction-authorized delegation and additional token use; it does not establish that every task benefits from multiple agents.
