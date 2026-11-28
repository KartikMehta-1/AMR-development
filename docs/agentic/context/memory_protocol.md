# AMR agent context and handoff protocol

Each role uses the same project briefing and a small role-specific handoff. These repository files preserve decisions and work between sessions; they do not train a model, create a private persistent agent or load themselves into an already-running session. Follow the loading instructions at each new task and after a handoff or context compaction.

## Load and refresh

1. Follow the context order in `AGENTS.md`, including permissions and ownership. Read the team roster, the relevant role contract and required skills completely.
2. Read `docs/agentic/context/project_brief.md`, this protocol and the roster's `context` file for your named role. For the role-file fallback, use the same role handoff; no special client feature is needed to read it.
3. Read the current task packet if one exists. Identify the human-authorized mode, exact write set, dependencies and acceptance criteria. Proposed next tasks in memory are not authorization to execute them.
4. Run `python agent_harness/software/validate_context_memory.py` when Python 3.11+ and PyYAML are available. It is read-only and never launches the robot. If unavailable, report that limitation and inspect relevant current sources and changes manually.
5. On a changed source, re-read that file and affected producer/consumer sources before using the related memory. Consult the roster, collateral index, Git status/diffs and current native files. A passing snapshot check covers only listed files, not the whole repository or live runtime.
6. Distinguish approved intent, implemented source, source-only test evidence and dated hardware evidence. Current implementation can contradict intended architecture; flag the gap without treating either as permission to bypass safety.

A stale note is a reason to investigate, not a hardware-readiness signal. If sources are missing or contradictory, report the uncertainty and proceed only with safe work that does not depend on the unresolved assumption. Do not simply replace the hash to make a warning disappear.

## Keep handoffs useful

Role-specific knowledge has three linked layers: roster-mapped skills describe
how to work; the role YAML records current decisions/evidence/next tasks; domain
harnesses provide reusable checks or operating gates. Put existing repository
file paths for the latter in `source_refs`, so they use the same source-freshness
mechanism rather than a second private store. Add a new skill/harness only when a
real task or repeated defect needs it; do not create sixteen duplicated manuals.

An agent is instantiated for a task using that durable role bundle. A suitable
agent thread can be reused for related work, but new/restarted agents reload the
files; neither task completion nor stored conversation implies automatic learning.
The coordinator records reviewed improvements within the task's declared
maintenance write set, using the bounded 2026-10-18 authority recorded in the
delegation policy. Permission changes and personal memory remain separately authorized.

`engineering_team.yaml` maps each role to its handoff, skills, reviewers and sources. The role YAML contains dated orientation, source references, carry-forward constraints and pending questions. Initial files are explicitly `orientation_only`; they do not claim the specialist has inspected all its sources. `last_handoff` and `last_validation` remain null until an actual task produces evidence.

For an authorized task whose write set includes context maintenance, update the affected handoff with:

- Task packet path, date and source revision or reviewed file hashes.
- What was decided, implemented and checked, with links to evidence and the authority for consequential decisions.
- Exact checks and pass/fail/skipped results; source-only versus simulation versus supervised hardware evidence.
- Unresolved questions, affected consumers and the next smallest useful step.

Keep detailed code, datasheets, CAD and circuit explanations in their canonical locations. Link to them rather than copying whole manuals or duplicating pin/rating tables. Keep secrets, credentials and unapproved private data out of handoffs.

## Integrate changes once

The coordinator serializes shared briefing, interface and tracker edits. Each task assigns one writer for a shared file. Read-only reviewers return proposed context corrections in their results; they do not write their own memories. Ordinary review requests do not authorize documentation edits.

When a source changes, review the affected memory claims and update the canonical decision/checkpoint first. Then amend the relevant handoffs and briefing within the authorized write set, and update only the reviewed entries in `source_snapshot.yaml`. Capture SHA256 from the saved bytes with a read-only file-hash tool. Record reviewed paths and remaining unreviewed changes in the task packet. Updating a snapshot means acknowledging source identity, not qualifying all its engineering content.

The validator reports which shared or role sources differ. It does not automatically synchronize, rewrite documents or decide engineering truth. All agents share relevant repository knowledge; the role split limits loading and responsibility, not filesystem access. Tool access still depends on host policy and authenticated connections.

Skill, role, permission and personal-memory changes require their own maintenance authority. This context setup does not grant perpetual self-modification, automatic commits, deployment or scheduled work. Lessons may be proposed for review; they become reusable skill changes only through the existing reviewed workflow.

## Use the team

Ordinary tasks follow `docs/agentic/agent_delegation_policy.md`: handle simple work directly and automatically select bounded specialists when substantive work or risk warrants them. Kartik can name roles or request direct handling. Supply common context, the role handoff, relevant source pointers and required evidence. This standing delegation authority does not authorize edits on a review task or any hardware action.

On the first real task, verify that the client discovers the named agent and that it actually reads its assigned context. Source validation cannot prove client discovery, instructions being loaded or future compliance. The same documents remain usable by the primary agent following a role manually.
