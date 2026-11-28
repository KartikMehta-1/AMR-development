# Persistent role knowledge and PCB-A resume implementation plan

> **For agentic workers:** Use the AMR selective-delegation policy: primary writes
> shared files; electrical next-step analysis and final review are read-only.

**Goal:** Apply task-scoped agents with persistent project-owned role knowledge,
capture the PCB-A lessons in a usable operating checklist, and resume from the
accepted placement checkpoint without changing native CAD in this maintenance task.

**Architecture:** Existing role definitions, roster skills and YAML handoffs remain
authoritative. Link domain checklists and evidence; no duplicate memory service,
agent framework, new server or unrequested permanent agents.

**Tech Stack:** Markdown/YAML and existing source-only Python validators.

**Spec:** `docs/superpowers/specs/2026-10-18-pcb-design-harness-design.md` supplies
the broader direction. This bounded increment implements the role/operating-guidance
layer only; the general-purpose executable PCB evidence CLI remains pending.

## Global constraints

- User authorizes the role-knowledge/harness update and asks to return to PCB-A.
- Existing dirty work is preserved; no commit, permission/tool/config/native change.
- Only primary writes shared docs/handoffs; specialists/reviewer remain read-only.
- No stale snapshot rebaseline, automatic runtime, recursive delegation or private memory.
- Keep the current checkout because it contains the untracked native evidence and
  existing team changes; no worktree creation/moving or cleanup is in this scope.

## Review focus

- A saved role file must not imply an always-running or self-trained worker.
- Knowledge updates require evidence and bounded maintenance authority, not a
  license to rewrite safety, tool permissions or unrelated skills automatically.
- Existing source validators test structure, not executed agent behavior or PCB safety.
- Prior native-GUI exceptions must not become blanket future mutation permission.
- Interrupted closeout must not leave an obsolete blocked headline as current status.

## Tasks

### 1. Persistent role dispatch and reusable checks

Files: `docs/agentic/agent_delegation_policy.md`, `context/memory_protocol.md`,
`agent_harness/pcb_design/README.md`, two new behavior scenarios, harness README,
and `docs/agentic/lessons/2026-10-18-pcb-native-operations.md`.

- [x] Define fresh focused dispatch, suitable-worker reuse and independent review.
- [x] Define how role-specific skills, handoffs and domain harness references persist.
- [x] Record the evidence -> focused regression -> review -> scoped update loop.
- [x] Add end-to-end PCB operating gates and the concrete PCB-A failure lessons.
- [x] Run existing harness/static/team validators; do not call scenarios executed tests.

### 2. Reconcile PCB-A and role handoffs

Files: placement task packet and JSON verification record; build log, layout
progress, tracker; architect/electrical role handoffs and this plan.

- [x] Verify current board and prior reopened-evidence hashes; preserve native files.
- [x] Record the final independent GO already returned in this conversation, with
  provenance and the interrupted editor-close/final-settings check still outstanding.
- [x] Supersede obsolete headline checkpoints, not erase the historical ledger.
- [x] Get electrical next-block recommendation; document exact next refs and holds.
- [x] Update affected role handoffs with links and honest source-only validation.

### 3. Bounded independent review and handoff

- [x] Reviewer checks changed files, permission boundaries and source-bound claims.
- [x] Fix material findings; rerun focused checks and final native hash guard.
- [x] Report what changed, what remains partial, and the immediate PCB-A next step.

## Execution ledger

- Started: primary sole writer; electrical specialist resumed read-only for next
  block analysis. The earlier full harness proposal is not claimed implemented.
- Policy/protocol, linked PCB operating checklist, demonstrated lessons and two
  new behavior scenarios implemented;18scenario definitions validate. Static
  contracts and16role/24asset structural checks PASS. Team validator tests15/15.
- Architect/electrical handoffs updated by primary; eight-part U4/sense batch is
  proposed, not placed. Native board/snapshot hashes still match accepted state.
  All35native files checked: only expected PCB differs from preplacement;34others
  remain exact. No native edit, server/tool change or UI operation performed here.
- Context validator initially reports22historical stale inputs plus3changed docs
  and4new references from this maintenance. After focused review, acknowledge only
  those7reviewed entries; preserve all22old warnings. Context validator unittest
  currently13/15: the two positive live-repo checks fail on snapshot staleness,
  not a new code change. Do not claim the suite green or suppress these findings.
- Final independent documentation gate: GO, no material findings. Reviewer
  rechecked current native/snapshot identities and bounded permission semantics;
  no native operations or test reruns by reviewer. Only the7reviewed source
  snapshot entries were acknowledged; the original22stale findings remain.
- Final harness18scenario/static/team16role24asset checks PASS; final context
  validator FAIL22historical changed sources, no new missing references. Context
  unit suite remains13/15 (two live-repository positives fail on old stale hashes).
  Native PCB remains7e632e0e...7d64. No code/native mutation, commit, tool/global
  configuration, personal-memory update, hardware or fabrication action.
- Next native placement requires a permitted metadata-preserving authoring path;
  existing GUI exception covers only the original seven. Ask to extend it to
  remaining placement work, not circuits/routing/refresh. Proposed eight-part
  block coordinates still need actual geometric qualification before any move.
