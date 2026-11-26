# PCB-A physical-part maps and India sourcing

Date: 2026-10-09. User requests relay pin maps, connector and converter selection
with Indian purchase channels such as Robu and element14. No purchase authorized.
User also requests future use of the believed five-wire battery interface.

## Scope

Primary sole writer: PCB parts/source-selection register, relevant PCB plans,
battery evidence/component-specifications notes, build log and project tracker.
Native KiCad remains unchanged in this research pass; symbols/footprints must
not be frozen from incomplete exact-part pin or duty evidence.

Relay specialist: read-only exact terminal maps and India listings.
Converter specialist: read-only module selection against battery/thermal budgets.
Focused reviewer: read-only consequential power-interface/selection checks.
No recursive delegation, suppliers contacted, carts/orders, energized tests,
firmware, runtime or motion. Dates/availability are retrieval snapshots, not promises.

## Baseline and constraints

- Prior source audit:195 components135 named netsERC0, R1=4.7k. Confirm current
  hashes before reuse; current native source takes precedence over old context.
- Keep carrier-first PCB-A/B/C, Nucleo-F401RE, MDD20A and existing arm module.
- Battery label12.8 V18 Ah3C; BMS limits unknown.14.7 V normal CV-upper only;
  actual low-loaded voltage/transient envelope not qualified. Proposed40 C
  exterior60 C local electronics air, not battery operating allowance.
- Five-wire connector: user belief, not verified pinout or communication port.
  Reserve future identification/protected sensing requirement; do not assume
  I2C/UART, order a mate, connect to STM or add raw-cell nets to existing harness.
- All actual-pad drawings, mating connectors/contacts/wire/tooling and derating
  must be identified separately from circuit-level suitability and stock.
- Canonical sources: build log, connector P4 contract, device budget, relay
  selection, battery review and current native XML/schematics.

## Completion

Deliver a bounded selection/register with primary technical sources and Indian
listing evidence, definite versus conditional choices, explicit remaining gates
and next KiCad implementation order. Source-only validation and final focused
review; no purchasing or fabrication readiness claim.

## Results

- Complete sourcing/pin-function register: `PCB/PCB_A_INDIA_PARTS_SELECTION.md`.
  Primary technical URLs and exact India-facing listings recorded; snapshot
  stock/MOQ and inaccessible/unsourced items distinguished. No checkout/contact.
- K1 terminal map confirmed; CP/CPH Form-A geometry unresolved despite exact
  CAD entries identified. K5 CPH sourcing weak: CP1a alternative proposed but
  not adopted. Complete connector-family proposals preserve P4 logical counts;
  J2 requires6 pads, J8/J10 manufacturer numbering remains held.
- Conditional TDK i1C MOD2 / i6A MOD3 module candidates with external fuse,
  trim/sense/enable/decoupling and thermal/input holds; native modules unchanged.
  USB approximately6 A protection remains distinct from8 A converter reserve.
- Five-wire interface monitoring requirement reserved after identification;
  no pinout, AFE, new physical connector or raw-tap connection added.
- Aligned connector plan, battery review, requirements, component specs, power
  budget, relay follow-up, next-phase plan, issue register, build log and project
  tracker. Stored role memory/snapshot hashes were not rewritten.
- Independent system-safety selection review: initial material corrections
  applied to draft map (K3_COIL_LOW/K5_COIL_LOW; ORIN_CONV_OUT_POS before RSH3;
  USB_AUX_FUSED_POS/USB_5V around MOD3). Final scoped PASS, no remaining material
  correction; reviewer independently checked14 native hashes and maker controls.

## Exact checks and outcomes

Working directory: `D:/Kartik/Projects/AMR`; interpreter:
`C:/Users/Kartik/miniconda3/python.exe`. No command starts robot runtime.

- `python PCB/_india_parts_20261009/audit_sources.py`:PASS. Calls exact local
  KiCad9 CLI `sch export netlist --format kicadxml` and `sch erc --format json`
  on the saved complete root, compares source hashes and component/pin/net
  attributes with `_battery_review_20261009/final*`.195 components/135 named
  nets/0 ERC; all14 native files identical before/after. Evidence in new dated
  folder, earlier evidence not overwritten.
- `python agent_harness/software/validate_harness.py`:PASS16 scenarios.
- `python agent_harness/software/run_static_contract_checks.py`:PASS.
- `python agent_harness/software/validate_context_memory.py`:FAIL during context
  loading, existing stale source snapshots. Current source read instead; no
  memory-refresh authority inferred or snapshots silently repaired.
- `git diff --check --` followed by all scoped documentation/helper paths:PASS
  (Git notes normal future LF-to-CRLF normalization for tracked docs).
- New register/helper/task-packet whitespace and audit-helper syntax checks:PASS
  using read-only `python -c` compile/line assertions. New untracked files were
  checked separately because Git diff omits them. Final scoped Git rerun PASS.
- All-sheet visual review, simulation, bench/hardware, motion, purchase and
  fabrication:NOT RUN. No physical qualification or release follows from PASS.

Next: exact CP Form-A drawing/cavity maps and full harness procurement; then
actual carrier/hub/module identification and low-input/hot operation/support
circuits before serialized backed-up native symbol/footprint edits.
