# KiCad 10 MCP evaluation for the AMR

2026-10-13. Decision: use Konnect for controlled PCB work and continue a staged
KiCad 10 pilot. Do not migrate the complete AMR design or trust automatic wiring
and synchronization without independent checks yet. Live PCB manipulation works,
but the test exposed connectivity and library/metadata limitations.

Latest autonomous continuation supersedes earlier manual-GUI next steps below:
Kartik requested no further asks to operate KiCad. The backed-up PCB-A copy was
saved via native IPC;190component records and zero tracks were preserved. It is
now mixed-generator(board10.0/schematic9.0), not fully migrated. Fresh DRC still
has194parity/439unconnected items and no design-rule/library findings. Dry-run
sync refuses190root-path identity cases matching
[Konnect issue723](https://github.com/mixelpixx/Konnect/issues/723); no sync or
unsafe relinking applied. Independent close/overview review passes all8main
pages, but converter flag text collisions remain: attempted field edits were
rejected. Orin return-label repair preserves the complete graph/ERC0. Model
archiving is partial; all72active source files remain unchanged. See the
[current checkpoint](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md).
Reopen, metadata/model portability and final converter readability gates remain;
no whole-project promotion or fabrication readiness is claimed.

## Tested versions and scope

The installed legacy KiCAD MCP is version 2.8.2; Konnect is 0.13.0. KiCad 9.0.6
and 10.0.6 are installed side by side. The legacy server is restricted to 18
schematic tools by the current Codex configuration; its GUI driver is disabled.
Konnect advertises 228 domain tools across 21 toolsets, plus seven router tools.
This is a comparison of the configured workflows, not proof that the complete
legacy backend lacks equivalent functions. [The upstream Konnect project](https://github.com/mixelpixx/Konnect)
describes the new IPC architecture and beta status.

Component lookup timings used the same USB converter R4, three sequential,
alternating requests per server. Further checks used a disposable four-part
LED/resistor/capacitor/connector project, not an AMR circuit. All trial mutations
went through Konnect. No legacy mutation-speed comparison was performed.

## Observed comparison

| Check | Legacy configured workflow | Konnect observed result |
| --- | --- | --- |
| Component lookup median | 3.935 s | 2.235 s |
| Pin lookup, one call | 3.367 s | 2.561 s |
| ERC, one call on same trial | 7.971 s, zero findings | 7.702 s, zero findings |
| Query information | Includes individual field positions; useful for decluttering | Structured UUIDs, units, mirror state and properties; basic component getter omits field positions |
| Schematic authoring | Not mutation-tested in this comparison | Four parts placed in one batch; value/custom-field/field-position edit and refusal on nonexistent reference verified |
| Actual connectivity | Generated netlist exposed the unintended short | CLI-exported netlist exposes it; quick netlist summary reports zero nets for this unlabeled wired circuit |
| PCB control | Not exposed in the current legacy configuration | Live schematic sync, outline, four moves, one rotation and one trace verified through IPC |
| Checks after sync | Not tested | Four library mismatch and four metadata parity warnings; four intentional unrouted connections |

The lookup median was about 43% lower in this small sample. This is RPC elapsed
time, including app overhead, not a broad speed or token benchmark. ERC improved
only slightly. Quick netlist summary and generated/exported netlists do different
work, so their timings must not be compared as equivalent operations.
Konnect's internal call log reports the sampled live move/read/route operations
in milliseconds, but user-visible calls still take seconds.

## Reliability findings

1. **Automatic schematic connection needs explicit path review.**
   `batch_connect_pins` reported five connections without errors, but routed
   the LED return along the supply line and across the resistor/LED. The native
   export contained ONE net with all eight pins instead of the required three.
   Both ERC implementations reported zero findings because passive-pin rules
   do not express this circuit's intended topology. Explicit wire paths through
   Konnect repaired the disposable test. The final export has exactly:
   `{J1.1,R1.1,C1.1}`, `{R1.2,D1.2}`, `{J1.2,D1.1,C1.2}`.
   Preserve net-membership checks; an ERC pass is insufficient.
2. **Use the full export for connectivity decisions.**
   `export_netlist_summary` returned four parts but zero nets and `~` for the
   unlabelled connected pins. It is not an authoritative wire-connectivity check.
   The legacy generated netlist and Konnect's CLI export agreed on the short.
3. **Schematic sync is not a clean migration gate yet.**
   Dry-run/apply correctly transferred four footprints and three pad-net groups
   in one reported undo transaction. Live positions/rotation and a single
   0.25 mm test trace were read back. DRC after ordered live save reported four
   `lib_footprint_mismatch` warnings and four `footprint_symbol_field_mismatch`
   warnings. Four unconnected items are intentional because only one edge was
   routed. Placement score 100 does not clear these findings. The root cause of
   the sync warnings remains unclosed; no physical geometry fix is assumed.
4. **Invalid-target refusal worked.**
   Editing `NONEXISTENT99` returned `stale_target`; the schematic SHA256 was
   identical before/after. Readback and saved-file checks are still required
   after every actual mutation.

## Compatibility and preservation

The first KiCad 10 main-project ERC found eight library warnings for U1/U2/U7/U8.
The stock INA226 symbol now names a TSSOP footprint rather than the KiCad 9
VSSOP name. The returned old/new land rows also differ: X = +/-2.20 mm versus
+/-2.15 mm. Do not treat this as a harmless rename or refresh all footprints.

Before the evaluation request, project-scoped `Package_SO` and `Sensor_Energy`
bindings were added through Konnect after hash-verified backups. They point to
the installed KiCad 9 libraries and preserve the current draft identity.
Fresh KiCad 10 main ERC now has zero errors/warnings. The full before/after
exported graph is identical: 194 components and 135 nets. All eight main
schematics, board and project files are byte-preserved. USB and Orin boards are
also unchanged. The two library tables are the only canonical native edits.

These absolute library paths are a host-specific compatibility bridge, NOT a
portable library solution or completed KiCad 10 migration. Keep KiCad 9 installed
until project dependencies are archived or intentionally migrated. No component,
fuse, connector allocation, protection behavior or AMR copper changed here.

## Recommended next step

Use Konnect as the primary tool for bounded live PCB edits, retain legacy
read/visual tools where they help, and use full native netlist/ERC/DRC evidence
after changes. Keep automatic wire routing and automatic whole-board placement
out of the default AMR workflow. Schematic rendering remains file-based; native
PCB IPC does not provide automatic schematic layout quality.

Before whole-project migration:

1. Test a supported library refresh or native KiCad update on the disposable
   board and resolve the eight sync warnings without suppressions or pad drift.
2. Make a complete backed-up project copy, including local libraries; review
   KiCad 9/10 library deltas, custom footprints and model paths individually.
3. Save/reopen the COPY in KiCad 10 and require identical intended hierarchy,
   net graph, part identities, pad nets, placement and existing copper, with
   reviewed ERC/DRC differences and all-sheet readability.
4. Only after that gate, switch the active project; retain a recoverable KiCad 9
   checkpoint. No routing/protection HOLD is waived by changing versions.

For efficiency, the current Konnect config eagerly exposes all toolsets. An
on-demand setup is preferable for ongoing work, but no global settings were
changed and token savings were not measured. Purchases, manufacturing outputs,
robot firmware/runtime and hardware tests remain outside this evaluation.

## Staged migration continuation

2026-10-13 continuation after Kartik approved the proposed next steps.
The accidentally closed disposable editor was recovered; the active AMR boards
were not opened for mutation. Trial library refresh removed three of four
library warnings, but one library warning, four metadata warnings and four
unconnected items remain. Exact footprint placements, pad nets and the routed
trace were preserved; inactive pad defaults and one 1 nm R1 pad coordinate
changed. Native KiCad update on the disposable project is pending user action.

Three complete source-folder copies are now prepared under
`_kicad10_migration_20261013/project-copy/`. Their used electrical libraries are
frozen to hash-verified KiCad 9 definitions with project-relative bindings.
This removes all 123/5/13 initial copy library warnings for PCB-A/Orin/USB
without changing any native design file or placed footprint. ERC is zero on
all three. Complete exported graphs match: 194/135, 10/5 and 17/12 parts/nets.

Saved copy DRC still has 190/10/17 metadata warnings, PCB-A's four intentional
DNP parity cases, and 439/27/50 unconnected items. These are not suppressed or
reported as a clean board. All 72 canonical folder files remain unchanged;
only six COPY library tables changed. Forty-four frozen library assets verify.
Stock model paths, native save/reopen and all-sheet rendering remain migration
gates; no active project has been upgraded.

See the [migration checkpoint](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md)
and [verification results](_kicad10_migration_20261013/verification-results.json).
The original evaluation measurements and dated reports below remain historical
evidence rather than being replaced with the new results.

## Native synchronization result

Kartik's native project-manager update clears the remaining one library and
four metadata warnings on the disposable board. Fresh ERC0; DRC0design-rule
findings,0parity and4intentionally unconnected items. No exclusions or severity
changes; the cleared checks remain enabled. Four-part/three-net graph, all eight
pin memberships, component identities/placement/rotation and the single trace
are preserved. R1 is restored to nominal1.025mm pad width; one pad's position
remains1nm from the original IPC-created value. Do not claim bit-exact geometry
or that Konnect alone resolved the synchronization gaps.

The trial gate now supports continuing on isolated AMR copies, not promoting
the active design. Next: native F8 field update of the PCB-A copy without
replacing footprints, removing parts, or refreshing libraries, followed by exact
checks. [Native test evidence](_kicad10_migration_20261013/trial-after-native-checks.json).

## Evidence

- [Timings](_mcp_evaluation_20261013/benchmark-results.json) and
  [internal call records](_mcp_evaluation_20261013/konnect-recent-call-evidence.json).
- [Disposable project](_mcp_evaluation_20261013/MCP_Trial.kicad_pro),
  [failed automatic-wiring copy](_mcp_evaluation_20261013/auto-wire-failed.kicad_sch),
  original/final `trial.net` and `trial-final.net` in the same directory.
- [Final trial ERC](_mcp_evaluation_20261013/trial-erc-final.json),
  [trial DRC](_mcp_evaluation_20261013/trial-drc.json),
  [main ERC](_mcp_evaluation_20261013/main-erc-final.json).
- [Main source baseline](_mcp_evaluation_20261013/canonical-source-baseline.json).
  Library-table backups are in `_fuse_harness_20261013/backup-before-library-binding/`.

Primary bounded review only. The attempted electrical specialist could not
start because its model was at capacity. No independent full migration or
whole-board readiness review is claimed. The temporary trial board remains
open in KiCad 10 for inspection; no AMR board was opened for mutation.
