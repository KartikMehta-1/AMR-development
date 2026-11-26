# PCB-A direct converter integration

2026-10-13 task. Status: schematic integration implemented; physical PCB update
blocked by the connector's identity check. Not fabrication-ready.

## Approved change and ownership

Kartik explicitly requested that the Orin and USB converter components be
integrated directly into PCB-A after discussing the daughtercard trade-off.
The objective is fewer separate boards, converter harnesses and interfaces.
Retain the selected packaged power modules; this is not a discrete switching-
converter redesign. No further user-operated KiCad step is the default workflow.

The electrical specialist is the sole native writer for the canonical project:
`PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/`. The coordinator owns authored
architecture/interface/checkpoint/tracker updates. Independent review is
read-only. Existing dirty work is preserved; no commits, purchases, fabrication,
firmware/runtime changes or energizing are authorized.

## Design contract

- Integrate TDK I1C2W010A120V-001-R and its exact local support circuit from
  `PCB/AMR_Orin_Converter/`, including its documented negative-enable link,
  nominal12V/no-trim configuration and local capacitors.
- Integrate TI TPSM63610RDFR and its exact local support circuit from
  `PCB/AMR_USB_Converter/`, including the selected C8 alternate and feedback,
  frequency/bootstrap parts. Do not import its external input/output headers.
- Replace PCB-A MOD2/MOD3 four-node adapter symbols/footprints, not MOD1.
  Separate schematic sheets may improve readability; they still describe ONE
  physical PCB-A. Standalone converter projects remain test/reference designs.
- Preserve F6 -> Orin converter -> RSH3 -> Orin power output. Preserve
  F8 -> USB converter -> U9 -> RSH4 -> J6/hub. All returns remain PACK_NEG.
  No direct-hub bypass, alternate battery feed, new AUX entitlement or revised
  fuse/current/voltage guarantee is introduced.
- Keep U9/Q6 service control, its normally-ON/return-ON intent and the existing
  UI/emergency architecture. The separately drawn USB OV/RevB/startup proposals
  are NOT included; their coordination/startup/thermal/carrier HOLDs remain.
- Reuse the drawing-derived, previously reviewed module lands and exact
  pin maps; preserve their qualified source identity. Source-level acceptance
  is not finished-hole, stencil, solder, thermal or physical process release.

## Implementation sequence

1. Verify editor/lock state and complete hash-verified project backup; export
   current graph and baseline ERC. Baseline194electrical references/135nets,
   190placed footprints/zero tracks is dated evidence, to be refreshed.
2. Allocate unique references and project-local library bindings. Add organized
   converter child sheets, with explicit input/output/common-return ports.
   Remove the redundant MOD2/MOD3 adapter interfaces from Sheet06 and connect
   the new converter circuits through the root, preserving downstream protection.
3. Compare the full native exported net graph against the exact intended delta:
   unchanged legacy component memberships and correct converter source mappings.
   Check polarity, feedback/enable/NC pins, global reference uniqueness,
   hierarchy and no unwanted cross-sheet net joins. Rerun ERC.
4. Render every changed sheet/root with readable close views. Independent
   reviewer checks electrical preservation and visual readability separately;
   repairs return to the native writer and invalidate affected checks.
5. Update the physical board only through supported Konnect/native IPC, with
   exact inventory/pad-net/identity/placement readback and complete saved DRC.
   Preserve existing staging/copper and the current provisional four-layer
   intent. Do not add unlinked, unnetted parts as a substitute for real sync.
6. Align canonical plans/BOM ownership and tracker to actual results. Record
   supported work completed and any unapplied board delta separately.

## Tool limitations and stop conditions

The ongoing KiCad10 migration is a separate isolated-copy workstream. No
whole-project promotion is assumed. Konnect0.13.0 previously rejected existing
board identity paths because it compared native root-prefixed paths against
root-omitting exported paths (upstream issue723). Do not strip UUIDs, relink by
reference, refresh every footprint, suppress rules or install unmerged patches.
Coordinate GUI binding with the root before opening a board; no IPC race.

If supported board sync remains blocked, finish connected, verified schematic
integration and report the physical layout as unchanged/pending. Do not claim
the whole PCB integration complete. Unexpected unsaved editors, source changes,
ambiguous maker maps or actual safety-interface changes require reconciliation.

## Evidence and handoff

Native implementation evidence belongs in
`PCB/_direct_converter_integration_20261013/`. The writer returns backup hashes,
actual reference map, permitted/observed graph delta, source/output hashes,
ERC/DRC categories, rendered changed-page set and any unapplied board work.
The context freshness checker currently flags22pre-existing stale entries;
current affected sources were refreshed, not blindly rebaselined.

## Implemented schematic and checked result

The canonical root now contains08_orin_converter and09_usb_converter. Sheet06
uses their outputs through root wiring instead of the old MOD2/MOD3 adapter
symbols. These are two schematic pages on the same physical PCB-A.

| Circuit | Actual PCB-A references |
| --- | --- |
| Orin packaged converter | MOD2 = I1C2W010A120V-001-R; C50-C55; R90 |
| USB packaged converter | MOD3 = TPSM63610RDFR; C56-C64; R91-R95 |

The standalone converter J1/J2 headers, mounts and board outlines were not
imported. Main J1/J2 are unrelated and remain. MOD1 retains its adapter footprint,
so the shared adapter library definition must not be deleted. Exact module lands
and selected sourcing fields are retained, including C63's KEMET100nF alternate.
The Orin enable-to-return0R and open trim remain; USB control/feedback and
intended NC pins match the standalone circuit. Three redundant power flags were
removed after actual ERC output-driver conflicts; no supply path was changed.

Full exported graph changes from194parts/135nets to215parts/146nets.
All192other component identities, sourcing values and legacy pin groups are
preserved.133old net names remain; two former Sheet06-local raw outputs use
explicit root aliases containing KiCad's `{slash}` escape. No explicit netclass
binding is lost: the project has only Default/no patterns, and the retained
custom clearance rule is scoped to U10 pads, not either renamed net.

Root ERC is0errors/0warnings. Hierarchy and child wiring/pin checks pass.
The independent reviewer confirms the complete authorized pin partition and
procurement/footprint mapping, not merely selected endpoint checks. Initial
visual review identified two input-label/flag-symbol collisions on08/09. The
writer moved only their local label anchors along existing wires; flags, ports,
components and all wire UUIDs remained unchanged. Independent final recheck
passes electrical preservation AND readability for root/06/08/09, with no open
schematic findings in that scope. The evidence now has exactly4overviews and
10correctly targeted close views, including Sheet06's actual A3/420mm width.
Untouched pages01–05/07 were byte-preserved, not re-reviewed in this task.

The complete53-file backup was verified before edits. The only changed original
intentionally edited design files are root, Sheet06 and the two library tables;
08/09 are new. The physical board remains byte-identical. The post-editor
configuration delta below supersedes the earlier project-file preservation
checkpoint. Detailed exact checks:
[implementation evidence](../../../PCB/_direct_converter_integration_20261013/implementation-evidence.md).
The earlier [strict verification checkpoint](../../../PCB/_direct_converter_integration_20261013/integration-verification.json)
predates the editor's automatic project housekeeping. The current
[graph/preservation split](../../../PCB/_direct_converter_integration_20261013/final-graph-preservation-split.json),
[label-repair split](../../../PCB/_direct_converter_integration_20261013/final-label-graph-preservation-split.json)
and [configuration diff](../../../PCB/_direct_converter_integration_20261013/post-close-metadata-diff.json)
are authoritative for the final scope: circuit checks pass, strict original-file
preservation fails on .pro/.prl, and configuration compatibility remains on HOLD.

## Physical board transfer and next step

The canonical PCB remains190footprints/600pads/zero tracks, still with the old
MOD2/MOD3 adapter placements. The integrated target is211footprints, NOT the
current physical board. The [pending handoff](../../../PCB/_direct_converter_integration_20261013/pending-physical-handoff.md)
lists two replacements and21additions, exact MPNs/lands, rail names and local
layout requirements. No unlinked or unnetted placeholder placement was applied.

After correcting the editor's isolated temporary-folder launch, Konnect verified
the sole requested canonical board over live IPC: four copper layers/135nets.
Supported `update_pcb_from_schematic(dry_run=true)` then returned CONFLICT with
190reference_identity_conflict diagnostics,0changes and0applied operations.
[Current live dryrun](../../../PCB/_direct_converter_integration_20261013/live-pcb-sync-dryrun.json)
supersedes the earlier unavailable-IPC preflight. No board save, upgrade,
reference relinking, root stripping or library refresh followed.
Custom USB-pad placement support was not reached by this failed plan; it is
unverified, not a demonstrated additional cause of the current refusal.

The unchanged saved board's DRC reports439unconnected errors,123library
warnings and258parity warnings. The board is out of sync with the new schematic;
those categories are not cleared by ERC0. Resolve a supported identity-preserving
transfer, then verify all retained pads/placements/artwork and new module lands,
and refine converter placement before routing. No user GUI-operation request is
made in this task; the sync limitation remains a tool/implementation hold.

Coordinator source-only checks: harness validation and static contracts PASS;
context freshness FAIL on22pre-existing stale entries, refreshed without a blind
snapshot update. Simulation, hot current/thermal, assembly fit/process, carrier/
hub/startup/backfeed and physical hardware acceptance remain unqualified.

## Post-editor configuration delta

The task-owned host PCB editor closed normally without a board-save or sync
application. Its automatic project housekeeping nevertheless changed two saved
files. The strict byte-preservation checker detected this and was not silently
waived.47original files remain byte-identical; the additional differences are
the project .pro and local-session .prl, separate from the4intentional edits.

The .prl delta is only the12net-inspector column widths. The .pro delta is not
just formatting: KiCad10 added schema/default fields, zone-creation defaults,
five severity entries and a Default tuning-profile field, and changed
net_settings.meta.version from4to5. No original severity entry, existing
netclass width/clearance/via constraint or exposed minimum constraint changed.
Two added severity entries are Ignore; these unreviewed editor defaults remain
a configuration compatibility HOLD, not validated routing/fabrication settings.
Board/root sibling generator metadata still reports9.0 and project format3;
this is not a completed project migration. No text restoration or speculative
native-rule rewrite was applied to conceal the differences.

The original53-file backup retains the prior project and session settings.
Review/reconcile those exact configuration deltas through a supported native
workflow alongside the identity-preserving footprint transfer. The failed
strict preservation result and successful scoped electrical/visual results
must be reported separately; the overall PCB integration remains incomplete.

Final scope handoff: [independent review](../../../PCB/_direct_converter_integration_20261013/independent-review-final.json),
[complete byte audit](../../../PCB/_direct_converter_integration_20261013/coordinator-final-byte-audit.json)
and [coordinator ERC](../../../PCB/_direct_converter_integration_20261013/coordinator-final-erc.json).
The host viewer closed normally with helper exit0; saved board SHA remained
910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4.
All four reviewed page source hashes and14current PNG identities are recorded.
