# PCB design operating harness

2026-10-18. Operating-guidance increment, not an autonomous CAD tool or electrical
certification. The full proposed executable checker is still pending:
`docs/superpowers/specs/2026-10-18-pcb-design-harness-design.md`.

## Start and resume

Follow AGENTS context order, current permissions, role/skills and relevant role
handoff. Select the exact canonical project/variant, not a backup/trial copy.
Read current task evidence before trusting a build-log headline. Record source
hashes, approved intent, actual implementation, unknowns and the next useful block.
Reuse unchanged source/tool-bound evidence; investigate changed dependencies.

Ask Kartik for consequential operating/architecture trade-offs, missing physical
identity/measurements and release/new authority. Retrieve recorded models, budgets,
pin maps and approved decisions first. Agents select routine electronics using
exact manufacturer evidence and qualified operating envelopes, not seller slogans.
Never assume a five-wire battery balance lead is a digital health/BMS interface.

## Gates and outputs

| Stage | Required work and exit evidence |
| --- | --- |
| Intake/adoption | High-level purpose, exact design/variant, source map, scope, unknowns, owner; gap assessment for an existing project, not a restart. |
| Architecture | Power tree, board split, interfaces and boot/reset/disconnect/emergency behavior; distinguish hardwired power cuts from UI motion permission and deferred firmware. |
| Budget/selection | Rail ranges; continuous/startup/stall/regenerative/fault envelopes; voltage drop, thermal/ambient assumptions, protection coordination; exact MPN/package, mates, manufacturer and current supplier evidence. Mark allocation versus measured/qualified limit. |
| Library | Reuse verified stock assets before custom assets; exact symbol-pin -> physical-pad -> manufacturer drawing mapping, view/polarity, NC and multi-pad potentials, drill/courtyard/model/mask/paste qualification. No placeholders in a released BOM. |
| Schematic | Build complete local functional circuits with visible local wires and concise explanatory notes; use labels for distant/common/hierarchical nets. Compare full intended graph/parts/hierarchy; ERC and readable root/child renders are separate gates. |
| Electrical closure | Worst-case/tolerance/application checks for protection, suppression, inrush, backfeed, reset/defaults, current/voltage sensing and thermal margins. Simulate material uncertainties with valid models; state omissions and planned bench checks. |
| Transfer/placement | Preview exact source-to-board delta; preserve board-only objects/exclusions/custom geometry. Fix mechanical/connector/service constraints, place complete switching/power blocks using actual pads/returns, then quiet circuits. No required part outside outline or overlapping installed body/courtyard. |
| Routing | Real fab stackup/copper/capabilities plus current/temperature-rise/drop assumptions -> explicit netclasses, vias/neck-downs/planes. Critical converter loops/returns first, power, quiet feedback/Kelvin, safety/control; deliberate zone fill/return review. USB power is not USB data. |
| Release review/package | Fresh source parity, full ERC/DRC and zero required unrouted items; mechanical/layer/drill/mask/paste/BOM/CPL/DNP/TP checks, exact package manifest, independent review and open-issue disposition. A clean DRC is not electrical/thermal/fab approval. |
| Prototype/production | Human approval applies to the exact prototype package, not ordering/energizing. Current-limited supervised bring-up and qualification follow. Production needs its additional validation/compliance evidence. Do not demand nonexistent prototype measurements before first analytical prototype design, or fabricate them. |

## Bounded native operation contract

1. One native writer. Discover the installed tool's capability and preservation
   evidence for the requested operation; qualify new/changed operations on an
   isolated representative native fixture/copy. Do not keep evaluating the same
   qualified operation for every component.
2. Preserve dependency-complete, hash-verified backups. A worktree omits untracked
   native files; it is not sufficient isolation for PCB-A's existing checkout.
3. Define the intended graph/placement/metadata delta and all held invariants.
   Use exports for analysis and supported tools for edits. No direct protected
   KiCad text patches, blind library refresh or silent source-path relinking.
4. Bind exact live document/project and expected preimage. Save must finish before
   dependent checks/exports. Inspect errors, per-item outcomes, source and coverage;
   `isError:false` or CLI exit0 does not prove every operation completed.
5. Check actual geometry and connectivity, plus native unit groups, models,
   attributes, fields, UUIDs, position exclusions and custom copper/mask/paste.
   Missing export coverage stays NOT VERIFIED; get targeted read-only evidence.
6. Use one full baseline/milestone snapshot and offline comparisons, with targeted
   changed-block readback between them. Reuse byte-identical candidate content
   checks, but prove real-main context and reopened persistence. Do not rerun
   hundreds of pad/graphic calls mechanically for every small trusted move.
7. Quarantine known destructive operations: this installation's `connect_pins`
   accidental join and live placement loss of `units/unit/pins`. Use explicit
   wires plus independent netlists. A geometry/DRC pass cannot waive metadata loss.
8. After an uncertain/partial write, inspect before retry; retry only unapplied
   work. One corrected retry after proven pre-mutation refusal is the normal
   investigation budget. Stop the failing path and propose a supported alternative;
   do not repair tools or evade guards as a side project.
9. Native GUI fallback requires an explicit current task-scoped exception.
   Earlier PCB-A permissions are not blanket authority. Qualified native board-only
   Save a Copy can avoid replaying fields when in scope and main preimage guarded;
   never promote copy project settings/libraries accidentally.
10. Review full-page and readable close-view outputs. Compare by object identity,
    not list order; native upright field angles may differ after rotation without
    changing pad geometry. Classify `.prl` view preferences and serializer defaults
    separately. Publish actual saved status before optional extra work; mark pending
    closeout explicitly so an interruption does not leave obsolete headlines.

## Evidence and limits

Keep a short current checkpoint separate from historical events: exact sources,
implemented change, checks/source/coverage, independent disposition, open holds
and next action. Link detailed artifacts instead of duplicating them into every
role memory. Labels alone are not verification; missing evidence is not a pass.

The existing `validate_harness.py` validates scenario structure and paths; it does
not execute these PCB procedures or evaluate an agent's behavior. See the proposed
specification for the still-unimplemented source/evidence CLI and rejection suite.
No ordering, CAD mutation, runtime or hardware action follows from this document.
