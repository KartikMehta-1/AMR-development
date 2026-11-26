# PCB-A layout progress

2026-10-18. Engineering draft only. No fabrication, purchase or hardware approval.

## Current checkpoint — seven-part placement applied

Main PCB SHA7e632e0e1033b88c4aeed3ee967e691d7f6b04edd95f1c6fb5c7c8bca8107d64.
U3,D10,L4,C12,C13,C14,C15 poses are saved and independently accepted.211footprints,
638pads,204held refs and native unit/model/attribute/graphic metadata preserved.
DRC624 has no new findings;474unrouted and23outside-outline converter/support
parts remain. This is not a full placement freeze, routing or fab-ready board.
Reopened evidence and independent disposition are linked in the current
[phase1 packet](../docs/agentic/work/pcb-a-layout-phase1-20261017.md). Normal
editor-close/final display-preference accounting was interrupted by physical
Escape and remains pending; accepted saved placement is not pending review.

Next: compact U4/C16/C17 plus R30/R31/C19/TP9/TP13 on the quiet output side;
then F7/U5/U6 and remaining logic support, complete Orin and USB local blocks,
whole-board mechanical/placement review, derived routing rules and routing.
Actual next poses require geometric qualification and a permitted metadata-
preserving edit path. Previous native exception covered the original seven only.
The sections below are historical; their blocked canonical-preimage statements
are superseded by this checkpoint. See the reusable
[PCB operating harness](../agent_harness/pcb_design/README.md).

## Historical checkpoint — placement preparation, not routing

Canonical PCB-A has211 footprints/638pads/144named PCBnets and remains
SHA256`a66a48c92734ac0137cbce4112dca64888c50b07bf94f0e7b67bc0a0c4e3ca77`.
Metadata synchronization is complete. Earlier190-footprint migration/sync holds
below are historical and superseded by the2026-10-14/17 integration/build-log
evidence. The canonical board is still unrouted; no placement freeze is claimed.

The first seven-part U3 logic-regulator placement was tested on an exact copy.
After correcting three silkscreen collisions, live and saved/reopened geometry
checks pass211footprints/638pads, seven expected rigid moves and204held refs.
The close view passes the bounded visual check; native DRC returns to baseline
474unrouted/146library/4intentional reservations. Global placement still reports
30/hard_fail due to23held converter/support parts outside the outline.

Independent preservation review nevertheless finds the MCP live placement
command removes `units/unit/pins` metadata from the seven moved footprints.
This is outside the pose-only scope: **copy NO-GO, not promoted**. A fresh
never-live copy's existing guarded closed-board MCP alternative was refused
before mutation because the reachable background KiCad endpoint could not
enumerate documents. Its board remains at the sameA66preimage; no guard bypass,
process kill, tool repair, source patch or canonical change was attempted.

The [routing constraints](PCB_A_ROUTING_CONSTRAINTS.md) now record floorplan,
branch paths, sizing inputs and release holds. The [task packet](../docs/agentic/work/pcb-a-layout-phase1-20261017.md)
and [refined preview](_layout_phase1_20261017/copy-refined-front.png) retain the
tested proposal. Next is approval for a native-editor placement workflow that
preserves all metadata, then logic downstream and complete Orin/USB block
placement. No power-copper dimensions, tracks, vias, zones or source nets changed.

## Historical checkpoints below

The dated sections below retain the progression of earlier work. They are not
the current footprint count, synchronization state or readiness statement.

## Active direct-converter integration

Kartik approved Orin and USB module/support circuits directly on PCB-A.
Separate converter pages are organizational, not extra physical boards.
The former MOD2/MOD3 adapter footprints and associated external headers/harnesses
are superseded in the intended final assembly; MOD1 remains. The connected
schematic is implemented: root/06 updated, new08/09,215parts/146nets/ERC0.
Independent electrical preservation and final root/06/08/09 visual review pass.
Two label collisions and the close-view crop defects were repaired without a
graph change. Live supported board sync refuses190identity conflicts, so the
PCB stays190footprints with old adapter placements;211is the integrated target.
[Actual implementation and checks](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
record this unapplied physical delta explicitly; no layout completion is assumed.
Existing board240x180mm/four-layer intent and unrouted staging are preserved.
USB primary-OV/startup proposals remain separate HOLDs, not part of this merge.
Native editor closure updated .pro defaults/schema and .prl column widths;
the exact compatibility delta is held for review, not blanket-exempted. Board
bytes and existing constraints remain unchanged. Overall integration is partial.

The dated checkpoints below predate direct integration; their old source/hash
preservation statements are historical. Current status is the section above.

Latest copy continuation: no further user GUI-operation step is requested.
PCB-A COPY native save preserved190component records/zero tracks; board10.0
with schematic9.0 is not full migration. Root-path identity conflicts block
Konnect dry-run synchronization; no sync applied. Independent readability
passes8main pages; converter flag-text repairs remain tool-limited. Orin
return-label repair preserves inventory/full net graph/ERC0. Model archive is
partial; all72canonical files remain unchanged. The
[current checkpoint](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md)
supersedes earlier manual F8 next steps below. No routing/protection HOLD waived.

## KiCad 10 tool evaluation

[Konnect comparison](KICAD10_MCP_EVALUATION.md) verifies live PCB edits on a
disposable project, not on PCB-A. Automatic wiring produced a short missed by
ERC; sync left library/metadata warnings. Recommendation: controlled tool use
and a staged copy migration, not an immediate full upgrade. Main source remains
KiCad 9 with two project-only library bindings to the installed KiCad 9 libraries.
The [migration continuation](../docs/agentic/work/pcb-a-kicad10-migration-20261013.md)
has isolated PCB-A/Orin/USB copies with frozen, project-relative electrical
library dependencies. Copy ERC0 and complete graph identity pass; all72active
folder files are unchanged. Copy DRC has0design-rule findings, but190/10/17
metadata warnings, four intentional main DNP cases and439/27/50unrouted items.
The subsequent native trial update clears all five remaining library/metadata
warnings with checks still enabled;4intentional unconnected items remain.
Graph, placement and trace pass, with recorded1nm R1 pad differences.
Next is native F8 field update of the PCB-A copy without refreshing footprints.
Models, native save/reopen of AMR copies, all-sheet appearance and
independent migration review remain open. No active promotion, pad refresh or
placement/routing/protection HOLD closure has occurred.

## Latest USB continuation

Latest capacitor/startup checkpoint: C8 now selects maker-verified nominal
C0805C104K5RACTU; its three hidden fields changed only. Fresh converter
ERC0/DRC0geometry/0parity/50unconnected; board still byte-identical/unrouted.
The [startup guard detail](_usb_startup_20261013/Startup_Detail/README.md) adds a
supervisor/open-drain proposal:6physical parts+2excluded contexts/5nets/ERC0,
primary final overview/close visual PASS. It replaces two RevB resistor paths
and would add four parts, not a separate board or six new main parts.
Conditional calculations are not all-ramp/source closure; undefined-input and
supervisor leakage, low/open/backpowered rail and dynamics remain HOLD alongside
RevB accuracy/ICC/backfeed. No main integration or routing; independent review
status in the [new work packet](../docs/agentic/work/pcb-a-usb-startup-20261013.md).
The following earlier2026-10-13 checks are historical checkpoints, not a review
of the newly selected C8 SKU or the guard.

Further2026-10-13 progress: converter C8/C9/R4/R5 exact MPN fields populated;
all17electrical references now selected, but lifecycle/stock/physical ratings
remain HOLD. Fresh metadata-only delta, ERC0/DRC0geometry/0parity/50unconnected
and independent changed-page review PASS. Board remains byte-identical/unrouted.
New [RevB control detail](_usb_margin_20261013/OV_Revision_B/README.md) has
23physical parts+2excluded existing contexts,21nets/ERC0 and exact source checks.
It supersedes the wired-OR PROPOSAL, not the main implementation. Conditional
margin improvements do not close common-mode/POR/backfeed/dynamic qualification.
See [routing preparation](AMR_USB_Converter/USB_ROUTING_CONSTRAINTS.md); no
placement freeze, routing or main R45 change has been made.

The separately editable [USB converter daughtercard](AMR_USB_Converter/README.md)
now has17electrical parts/12nets and an initial70x95mm four-layer native board:
21footprints/70pads including four board-only mounts. ERC0; DRC0geometry/text,
0parity,50unconnected. No routing or clearance waiver. Exact maker22pad geometry,
all62numbered padnets/paths and8NPTHs checked. Four capacitor placements, one
reference field and two header edge margins were repaired after verified backups,
without circuit changes.

The [independent primary OV candidate](_usb_design_20261012/OV_Candidate/README.md)
has11new physical parts and7excluded context symbols, ERC0 and independently
reviewed source/readability. Q6 gate-network/hot-leakage calculations progressed,
but guaranteed comparator HiZ leakage, nonzero-gate/reset/brownout/hot sink,
dynamic overshoot and hot loop loss remain HOLD. **Neither candidate is integrated
into PCB-A**; R45=33.2k and the main/Orin native checkpoint hashes are unchanged.
See the [work packet](../docs/agentic/work/pcb-a-usb-design-20261012.md) for final
board-preview review and remaining physical/process/routing gates.

The previously empty native board now contains190 footprints and600 pads on a
provisional240x180mm four-layer board. There are no tracks, vias or zones.
The dimensions,1.6mm thickness and provisional1oz copper are staging defaults,
not a high-current/thermal design or the final AMR enclosure allocation.

Open the existing `AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb`
in PCB Editor. The fresh [native preview](_physical_closure_20261010/initial-board-preview.pdf)
shows copper pads, silkscreen, courtyards and outline; it is not a manufacturing plot.
The parts are grouped by family/functional area to start placement, not yet arranged
for short current paths. Some small parts deliberately spilled outside preferred
zones in the packing proposal. Do not start routing this staging arrangement wholesale.

## What changed

- J2 has all six physical solder legs for its two electrical poles. J8/J10 use
  drawing-derived20/40-way header geometry. J4 uses a held legacy XT30 remap.
- K1 now has a nominal round-hole footprint; finished-hole fit, rectangular-leg
  solder process and body registration still need proof. K3/K5 also remain drafts.
- MOD1/2/3 footprints each contain two PCB-A power headers, not the raw converter
  module. Their supported external assemblies and coded harnesses are unfinished.
- F8 is included in intended population. USB power passes through it; do not omit it.
- F1 now has an explicit external-fuse-loop header interface. Pin1 is raw positive
  to the supported holder; pin2 is fused positive returning from it. BOTH are
  positive, neither is ground. The holder/fuse are separate external assembly items.
- The source electrical graph and root hierarchy are unchanged from component closure.
  The saved schematic has194 components,135 named nets and zero ERC findings.
- MOD2 now explicitly has four power-interface pins. Its raw module's enable/trim
  are daughtercard-local; two isolated obsolete NC placeholders were removed.
  All real connected nets, board pads and placement are unchanged.

## Checked result

| Check | Current result |
| --- | --- |
| KiCad saved-board parser | PASS |
| Every physical pad/net and schematic path | PASS;600 pads,135 named nets |
| Placement bounds/component bodies | PASS for nominal staging; not harness/3D fit |
| Independent source and bounded visual review | PASS for this staging checkpoint |
| PCB DRC geometry |0 violations with documented provisional U10-only0.15mm internal-pad rule |
| Unrouted connections |439; expected because routing has not started |
| Schematic parity |4 warnings: intentional DNP omissions J7/J11/K2/RPRE1 |
| Current/thermal, simulation, hardware, manufacturing release |NOT qualified / NOT run |

All required fitted references now have nominal physical PCB interfaces. This
does not mean they are electrically, mechanically or thermally qualified.
J7/J11/K2/RPRE1 are intentionally DNP reservations; do not invent footprints or
populate them to force a clean count. MOD2 raw control pins exist only on its
separate converter daughtercard circuit, not on this four-node PCB-A interface.
These warnings are explained, not suppressed; the full board is NOT DRC-complete.

The U10 rule relaxes ONLY clearance between two pads belonging to U10. Traces,
vias, other parts and all other copper retain the default0.2mm clearance.
The nominal0.15mm VSSOP gap must still be accepted by the selected PCB process.

## Converter continuation2026-10-12

The supplied TDK drawing resolved Orin's raw-land evidence gap. A separately
editable [Orin daughtercard](AMR_Orin_Converter/README.md) now has10electrical
components,14footprints/40pads including four mechanical-only mounts, five nets
and nominal70x95mm placement. ERC0, DRC0placement/parity findings,27unconnected;
final bounded schematic/native-preview independent review PASS. No routing,
fit/drill/joint, carrier-voltage or hot-current qualification is claimed.

[USB proposal](_converter_closure_20261012/usb_coordination.md) selects a
TPSM63610 supported subcard plus independent REF5025/TLV1821 OV monitor as the
next candidate, not an integrated circuit. The2.21M calculation/report agree;
Q6 hot off-state leakage, dynamic peaks and full hot loop resistance remain HOLD.
PCB-A R45=33.2k, U9/R42 and J6 remain unchanged. Do not simply raise OVLO.

## Next work in order

1. Qualify F1's external holder/interface without bridging raw/fused nets.
   Candidate holder04980900ZXT and fuse0498030.M are represented through a
   Phoenix1720796 PCB header with1777833 mate, not MIDI stud solder lands.
   Close coding against other same-family plugs, hot ampacity, supported holder,
   lug/crimp/torque process and the shielded short unfused path. No hot-plugging.
2. Close the new USB converter/primary-OV candidate worst-case budget, then
   integrate the COMPLETE monitor into PCB-A and rerun graph/ERC/visual/parity
   checks before backup-OVLO changes. Do not simply raise OVLO or reuse the held
   i6A overall+/-4% supply as though it met the voltage window.
3. Complete direct Orin/USB PCB-A placement, local bypass/feedback/return loops,
   assembly process and thermal/current qualification. Retain MOD1's supported
   assembly and remaining connector coding. Confirm actual Orin allowed voltage
   before connecting it;12V default and19V planning are not input permission.
4. Refine placement from connectivity: battery/F1/K1/main shunt and branch copper
   first; drive/arm current loops next; short Kelvin pairs and close INA226 filters;
   then compact U3 input/switch/diode/inductor loops and local IC decoupling.
5. Finalize board mounts, connector entry/strain relief, fuse service access,
   clearances, cooling and stackup/current budgets. Prove WCSP assembly capability.
6. Route the qualified design and repeat net/parity/DRC, visual, thermal/current
   and independent review. Only then prepare prototype manufacturing outputs.

Detailed evidence and exact checks: [work packet](../docs/agentic/work/pcb-a-physical-placement-20261010.md).
Later boundary/circuit work: [converter continuation](../docs/agentic/work/pcb-a-converter-closure-20261012.md).
Firmware/UI fresh-enable behavior remains deferred and is a HIGH commissioning
hold. No hardware-ready claim follows from an ERC0 schematic or staged PCB.
