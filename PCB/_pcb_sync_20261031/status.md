# PCB-A synchronization checkpoint — 2026-10-31

Current state: CANONICAL SYNC COMPLETE, independently accepted. Saved SHA256
03a684642e35616a4600c1dea4e61fc23c63238312f1b4aea1aa4e27d1658d4e.
223footprints,609exact source pin/net mappings;16additions,8obsolete removals,
11selected footprint replacements. All207retained poses and196non-replaced
native geometries/artwork/models/attributes/units preserved. H1-H4 unchanged;
outline/stackup/keepouts and project settings preserved. All20TPposition-file
exclusions retained; no populated part DNP. Only the PCB file changed among the
65backed-up files. Independent review: review-canonical.md. Canonical preview
action multiset exactly matched the qualified trial.

Fresh Konnect synchronization dry run after cleanup returns noop, zero conflicts,
zero changes and four preserved mounting holes; plan revision
61cfe74dd61a3a120b0cfdc405e7fb79456523e967505feacd5b21f5dd0c87e3.
Four intentional unassigned placeholders K2,RPRE1,J7,J11 remain absent from PCB.
Native F8 reports these as no-footprint errors; they were not silently ignored
or mistaken for additional physical parts.

Saved-file DRC remains INCOMPLETE LAYOUT:511errors/146warnings, comprising
158geometric findings,495unconnected entries and4known unassigned placeholders.
Baseline was474errors/272warnings,151geometry/474unconnected/121parity entries.
New larger footprints overlap old staging positions; no routing was introduced.
Placement/routing and remaining physical qualification are the next work.
The11replacement footprints correctly omit obsolete3D models; new3D associations
are pending. Non-replaced models were preserved. Canonical standalone PCB editor
is open for manual review. No purchase, board energizing or fabrication release.

User explicitly approved native F8 on2026-10-31. The saved/reopened
trial has223footprints,609matched source pin/net assignments, noDNP and all20
TPposition exclusions restored. Independent focused review accepts repeating
the qualified operation against the unchanged canonical preimage. See
trial-verification.json,review-plan.md and review-trial.md. Native preview DNP
messages were artifacts; they did not persist. Native F8 did remove TPexclusions,
which were restored through a scoped20-footprint native property edit. Exactly
eight obsolete parts were removed through MCP. Canonical application is next.

Initial state: PREVIEW ONLY, no PCB synchronization applied. Exact canonical board
opened in KiCad10.0.6, confirmed by typed IPC document/project identity.
The65-file SHA256-verified backup predates editor launch.

Konnect update_pcb_from_schematic(dry_run=true) returned status=conflict,
26conflicts, zero applied changes and revision:
8588b68a39c5a3ece86cc845a73643482af8f57c50bcb6cbbc6ff3f00cd1a09b.
This is not an applicable plan revision and must not be forced through apply.

Diagnostics:

-10footprint_id_changed: F2-F9,J8,J10.
-15reference_identity_conflict: C51,C56-C64,MOD3,R91,R93-R95.
-1routed_pad_net_change: RSH3pad1, legacyORIN_CONV_OUT_POS toORIN_OUT_POS.
-4unassigned footprints: K2,RPRE1,J7,J11, intentional placeholders/DNPs.
-27board-only items in the tool's identity-based accounting must not be
  assumed to mean27genuinely obsolete parts; regenerated symbol identities
  contribute to that accounting.

Saved baseline has215footprints,0segments/0arcs/0vias. Four zones are named
mount-hole keepouts with no net, not routed copper pours. The routed-net
diagnostic therefore appears conservative for this board. It remains a refusal;
no guard was bypassed and no tool repair was attempted.

Planned migration from the saved schematic, pending fresh independent audit:

-16additions: C65,C66,C70,C83,C84,C85,D15,D16,L5,R96,R97,R112-R115,U14.
-8obsolete removals: C50,C52-C55,MOD2,R90,R92.
-11footprint identity replacements: F2-F9,J8,J10,MOD3.
-Preserve H1-H4,200x200outline, four-layer stackup, all mounting keepouts,
  retained placements and unrelated custom footprint/model artwork.
-Expected223footprints after reconciliation:219assigned schematic parts plus
  four board-only mounting holes.

Native F8 is the available supported KiCad operation for these footprint and
identity migrations. Current PCB harness requires an explicit task-scoped GUI
exception; the installed Konnect skill also requires MCP-only writes by default.
The user was asked for that exception and explicitly approved it. Approval is
limited to this migration, not future native GUI work or broad library refresh.

Proposed options for a reviewed native preview if approved: replace changed
footprints; do not delete unmatched footprints automatically; use reference-based
relinking only after exact converter/reference audit. Retire only the verified
eight obsolete parts explicitly. Do not run a blanket library footprint refresh.
The native preview and copy qualification may identify further required changes.

Independent reviewer assigned read-only report review-plan.md. Full saved-native
snapshot is used for metadata/keepout/model preservation coverage absent from
the compact IPC inventory. live-components-before.json confirms live count215.
No DRC, placement/routing or manufacturing-readiness claim in this checkpoint.
