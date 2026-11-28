# KiCad 10 migration checkpoint

2026-10-13. KiCad 10.0.6 and Konnect 0.13.0. The active AMR designs remain
unchanged. Three isolated project copies pass schematic checks and preserve
connectivity, but native editor migration is not complete.

## Latest autonomous continuation (supersedes manual next-step requests below)

Kartik requested that work continue without asking him to operate KiCad. No
PCB-A native F8 operation by the user is assumed or required as the immediate
next action. The dated sections below retain the earlier sequence as history.

- Complete backups of all three copies were verified before native-save work.
  The PCB-A COPY was opened and saved through KiCad 10 IPC. All 190 component
  identities, values, footprints and poses, and its zero-track state, were
  preserved by full live readback. The board now records generator10.0; the
  schematic remains9.0. This is a mixed-generator copy, not full conversion.
- The save applied before a caller-side plain-text/JSON decode error. Readback
  confirmed persistence; it was not repeated. Fresh saved DRC remains0design-
  rule/library findings,194parity warnings and439unconnected items. Save/reopen,
  pad-level migration evidence and metadata synchronization remain incomplete.
- Konnect synchronization was DRY RUN ONLY:190identity conflicts. Native board
  paths include the root UUID whereas the expected exported paths omit it.
  This matches [upstream issue723](https://github.com/mixelpixx/Konnect/issues/723).
  No root stripping, reference relinking, footprint replacement, suppression or
  experimental tool patch was applied. Continue unaffected checks; keep sync HOLD.
- Independent readability review inspected all ten initial copy sheets with
  full-page and close views: all eight PCB-A pages PASS; both converters have
  power-flag text/wire collisions. Orin also had a return-label/wire collision.
  The latter was repaired through Konnect by moving COMMON_RETURN from
  (78.74,139.70) to(64.77,139.70) along its existing wire.
- Both attempted flag-field edits returned `Missing node: kicad_sch`; they were
  not applied. Current flag-field readback is unchanged; USB source hash is
  unchanged. Do not report either converter as visually cleared. Fresh native
  PNGs are saved with `-current` suffix; final repair/review remains pending.
- Both converter inventories are unchanged and fresh ERC has zero findings.
  Complete exports match their earlier exports apart from generation timestamps
  and the already-approved frozen Device-library URI. Exact values, identities,
  hierarchy and pin/net data remain unchanged.
- All38unique placed main footprint groups were inspected via IPC:27declare
  models,11do not. Five stock STEP assets were archived before the exact XT30
  model source was found missing. Archive completion and native-path rebinding
  remain pending; no similar model was substituted and no model entry changed.
- A fresh audit still finds all72canonical source files byte-identical to the
  copy-time manifest. No active design, routing or electrical architecture changed.

Evidence: [autonomous continuation](../../../PCB/_kicad10_migration_20261013/autonomous-continuation.json),
full reports/exports and current native PNGs in the same evidence directory.
Current primary-owned PCB-A COPY viewer remains open; do not externally rewrite
that open board. Continue supported copy checks without another manual-GUI ask.

### Converter packaging question

The daughtercards are a replaceable/independently qualified packaging choice,
not electrical isolation or a requirement for separate power rails. The selected
TDK i1C through-hole module and TI TPSM63610 soldered module with their local
support parts can instead be allocated directly to PCB-A, subject to assembly,
hot-loop/return layout, thermal area, layer stack and interface review. That
would remove separate converter-board interconnects. The user's question does
not yet authorize merging the native designs; no architecture change was made.

## Project copies and checks

The copies are under `PCB/_kicad10_migration_20261013/project-copy/`:

| Copy | Electrical parts / nets | ERC findings | DRC library or geometry findings | Metadata warnings | Other parity findings | Unrouted connections |
| --- | --- | --- | --- | --- | --- | --- |
| PCB_A | 194 / 135 | 0 | 0 | 190 | 4 intentionally omitted DNP footprints | 439 |
| Orin | 10 / 5 | 0 | 0 | 10 | 0 | 27 |
| USB | 17 / 12 | 0 | 0 | 17 | 0 | 50 |

These are checks of saved copies, not live-editor readback or fabrication
approval. The unchanged boards are still unrouted. Each complete exported net
graph matches its canonical source exactly.

All 72 files in the three source folders match the copy-time SHA256 manifest.
Within the copies, only six library tables differ from the originals. Native
schematics, boards, project settings, local libraries and placements remain
byte-identical. No active project was promoted or overwritten.

The copies include 44 additional hash-verified KiCad 9 library assets: 35 for
PCB-A and nine for the converters. Konnect registered these frozen electrical
symbol families and used stock footprints with project-relative paths. This
removed 123, five and 13 library-mismatch warnings respectively without
refreshing placed footprints or adopting KiCad 10 pad geometry.

This is not yet a fully portable dependency package. Stock 3D-model paths,
editor save/reopen behavior, library licensing/packaging and all-sheet
appearance still need their migration checks. The copied READMEs retain their
original relative evidence links; use this work packet and the repository's
canonical documentation for current evidence. Keep KiCad 9 installed.

## Metadata warnings

PCB-A has 174 missing custom-field warnings and 16 blank PCB Datasheet-field
differences. The four separate missing-footprint findings are J7, J11, K2 and
RPRE1, the existing intentional DNP cases. Orin's ten metadata warnings are
missing Manufacturer fields; USB's 17 are missing MPN fields.

Do not delete procurement fields from the schematic or suppress parity checks
to clear these warnings. The exposed Konnect schematic-to-PCB synchronization
does not repair all metadata fields: on the disposable test it reports a no-op
despite four remaining field warnings. Native KiCad synchronization is the next
test, not an assumed fix.

## Disposable test and editor recovery

After the editor was accidentally closed, Konnect correctly refused unsafe
saved-file mutation. The saved trial board matched its backup. A competing
KiCad manager accepted Ping but did not serve PCB document queries; reopening
the exact disposable board alone restored live PCB IPC.

The requested trial library refresh applied to all four parts. Fresh DRC
changed from four library warnings to one, while four metadata warnings and
four intentionally unrouted connections remain. Placement, footprint KIIDs,
pin nets and the single routed trace were preserved. Exact pad serialization
was not: inactive pad defaults changed, and R1 pad 2 moved by 1 nm. R1's
remaining library warning is unresolved; the rounding difference is a candidate
explanation, not a proven complete cause. No bulk refresh of an AMR copy or
active board is authorized by this result.

The pending user check is on
`PCB/_mcp_evaluation_20261013/MCP_Trial.kicad_pro` only:

1. Open its schematic and PCB editors in KiCad 10.
2. In PCB editor use Tools → Update PCB from Schematic (F8), then Update PCB.
3. Use Tools → Update Footprints from Library for the four test parts.
4. Save and close both editors, then report completion.

Fresh saved-file DRC and exact readback must establish what those actions did.
The [KiCad PCB editor manual](https://docs.kicad.org/10.0/en/pcbnew/pcbnew.pdf)
documents the native update commands. The
[IPC developer guide](https://dev-docs.kicad.org/en/apis-and-binding/ipc-api/for-addon-developers/)
documents separate instance sockets; a responding socket alone does not prove
that the intended PCB editor is bound.

## Native test completed

Kartik completed the native update through the existing project manager.
Reopening a PCB alone for IPC testing had put it in standalone mode, where
schematic synchronization is unavailable; no new project was required.

Fresh saved-file ERC has zero findings. DRC has zero library/geometry findings,
zero metadata parity findings and the same four intentionally unrouted
connections. The complete exported graph is unchanged: four components, three
nets, all eight pin memberships preserved. Native project settings retain the
same severity map and no exclusions; the cleared warning checks remain enabled.

Live IPC readback of the exact reopened test board confirms identical component
identities, values, footprint assignments, placement and rotations, and the
identical single trace including UUID, net, endpoints, layer and0.25mm width.
All pad nets are unchanged. R1 pad width is now the library's1.025mm rather than
the previously returned1.024999mm; its second pad remains at60.9125mm,1nm from
the original IPC-created position. Thus the bounded native sync test passes,
but exact original pad geometry and completely automatic MCP synchronization
are not claimed. Trial-root readability passes on the fresh native PNG.

The readback-only viewer was gracefully closed afterward; no agent native edit
was made. All72canonical project-folder files still match the copy manifest.
[`trial-after-native-checks.json`](../../../PCB/_kicad10_migration_20261013/trial-after-native-checks.json)
records the checks and hashes. Earlier reports remain dated historical evidence.

The next user step is native F8 field synchronization of the PCB-A COPY through
its existing project manager. Keep replacement, deletion and re-link-by-reference
options off; stop on unexpected added/removed parts or changed footprint
assignments. Do not use Update Footprints from Library on the AMR copy. Save and
close, then verify the resulting metadata, graph, pad nets, placement and DRC.
No active-project change is implied.

`canonical-main-position-reference.csv` provides a read-only placement reference
for the next comparison, not a production assembly file. It covers170unique
references;20footprints are omitted by their position-file attributes. It cannot
alone prove all190placements. The next native check still needs full inventory
and appropriate evidence for the omitted items.

## Task ledger and remaining gates

- Disposable native synchronization test: complete for this bounded step.
  Library/metadata warnings cleared without disabling checks; graph,
  placement and trace preserved, with the nanometre pad differences above.
- Isolated copies and frozen electrical dependencies: complete for this
  bounded step. Source bytes and all three graphs verified.
- Native KiCad 10 save/reopen, metadata repair, model-path checks and visual
  review: pending. Preserve pad nets, part identity, placement and copper during
  each operation; do not interpret DRC zero-geometry as routed readiness.
- Active-project promotion: not started. Require the preceding gates, preserve
  a recoverable KiCad 9 checkpoint and obtain a bounded independent migration
  review before promotion. No electrical, protection or thermal HOLD is waived.

The plan advances to native field synchronization of the isolated PCB-A copy.
The disposable result does not authorize an active-library refresh. Firmware,
runtime, hardware tests, purchasing and manufacturing outputs remain outside
scope.

## Evidence and validation

[`verification-results.json`](../../../PCB/_kicad10_migration_20261013/verification-results.json)
contains the hash audit, graph comparisons and DRC categories. Copy and frozen
asset manifests, complete saved DRC reports and exported netlists are in the
same directory. Historical evaluation evidence is retained in
`PCB/_mcp_evaluation_20261013/` rather than rewritten.

- Konnect `run_erc`: PASS, zero findings for each frozen-library copy.
- Konnect `export_netlist`: PASS; complete graphs match exactly, not the quick
  label-only summary.
- Konnect `run_drc(sync_live_board=false, refill_zones=false)`: zero design-rule
  findings on the copies; metadata/parity and unrouted findings remain as above.
- SHA256 audits: PASS, 72 active files unchanged, 44 frozen assets verified,
  copy changes confined to six library tables.
- `python agent_harness/software/validate_context_memory.py`: earlier refreshed
  check FAIL, 22 stale source entries. Current task sources were read directly;
  no blind rebaseline or personal-memory update was made.

Primary bounded source review only. No independent full migration, native
save/reopen, all-sheet appearance or hardware readiness result is claimed.
