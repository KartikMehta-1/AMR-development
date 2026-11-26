# PCB-A original provisional 3D assets

Checkpoint2026-10-21. User approved drawing-derived simplified models when exact
supplier3D files cannot be acquired. Nine original WRLs cover ten footprints.
They are visualization assets, not manufacturer CAD or fabrication qualification.

## Generated and checked

All links below are relative to this packet; files have also been hash-verified
identical in working and canonical `3dmodels` directories. All ten associations
are now saved and reopened on the canonical board as documented below.

| Ref | Filename in `3dmodels` | Scope / retained hold |
| --- | --- | --- |
| J8 | `Molex_90130-1120_J8_PROVISIONAL.wrl` |20pin shroud, pins and translucent lock envelope; latch contour omitted |
| J10 | `Molex_90130-1140_J10_PROVISIONAL.wrl` |40pin version; mating/service envelope omitted |
| J3 | `Molex_43650-0215_J3_PROVISIONAL.wrl` |Body envelope/tails only; pegs, cavity and latch not qualified |
| MOD2 | `PROVISIONAL_MOD2_TDK_i1C2W010A120V-001-R_STANDARD3p68.wrl` |Exact selected standard-pin suffix, six pins and nominal body |
| RSH1 | `PROVISIONAL_RSH1_Bourns_CSS4J-4026R-1L00F_HMAX2p70.wrl` |Selected1L00 body/force envelopes; sense feet deliberately omitted |
| L4 | `PROVISIONAL_L4_Bourns_SRP1265A-330M_LEADFRAME.wrl` |Selected lead-frame core/body, illustrative chamfers |
| K1 | `Panasonic_ACB36101_CB1a_T_P_12V_PROVISIONAL.wrl` |Exact4pin drawing map; conservative1mm seating separation remains HOLD |
| K3,K5 | `Panasonic_ACP331_CP1a_12V_PROVISIONAL.wrl` |Two separate4pin relays; conservative seated envelope |
| U9 | `TI_YWP0012A_PROVISIONAL.wrl` |Max body,12terminal blocks, original index mark; solder profile omitted |

Source drawings, dimensions, omitted features and hashes are recorded in
[Molex](molex/SOURCE_MANIFEST.md), [power](power/SOURCE_MANIFEST.md),
[relays](relays/SOURCE_DIMENSION_MANIFEST.md), and [U9](efuse/SOURCE_MANIFEST.md).
No restricted L500F STEP geometry was used or associated.

## Unit regression and verification

Native J8 preview of the initial nested-transform WRL showed compressed terminal
spacing and an offset body despite an offline calculation passing. Revised
files use flat absolute meshes with all vertices divided by2.54, no Transform
nodes. This avoids the observed transformation ambiguity; exact importer root
cause is not established. Use scale1, rotation0, offset0 in association dialogs.

Fresh2026-10-21 checks:

- `python -m unittest discover -s PCB/_3d_search_20261020/provisional/molex -p 'test_*.py' -v`:2tests PASS; emitted-mesh pitch/body checks.
- `python PCB/_3d_search_20261020/provisional/power/verify_power_models.py`:PASS;3models, closedmeshes, decoded dimensions, six converter pins.
- `python PCB/_3d_search_20261020/provisional/relays/check_flat_relay_wrl.py`:PASS;2models, literal body bounds/eight terminal centres.
- `node PCB/_3d_search_20261020/provisional/efuse/verify-flat.cjs`:PASS;12terminal centres/body dimensions.
- All9 generated assets match both project-model copies bySHA256:PASS.
- Strict non-model working-board comparison against `batch5-baseline`:PASS211footprints; no pose or electrical delta.
- Context-memory validator:FAIL for pre-existing stale source snapshots; no hashes rebased.

## Accepted native batch5,2026-10-21

The recovered native dialog accepted all ten model-only edits on the isolated
working board. Native Save Board File As then promoted the verified board to
canonical; explicit Open Board File reopened it and typed IPC identified the
canonical document under KiCad10.0.6. Its full3D Viewer renders the added bodies
and is left open for inspection. No blanket footprint refresh or quarantined
model IPC writer was used.

Canonical and working PCB SHA256:
`33DC5E0D96EBB18C7551A9C44A04E24BD993AABF16E76FFE20445C2374A03B43`.
Canonical project SHA256 unchanged:
`175946CEE2766E70EF303F45D4C10BFAD01FA0AF601677E4288F455A4A4C70A1`.
Dependency-complete preimage: `PCB/_3d_completion_20261020/batch5-baseline/`.
Strict comparison against that preimage: full non-model content identical,
211footprints. Only J8,J10,J3,MOD2,RSH1,K1,K3,K5,L4,U9 model entries changed;
all offset0, rotation0, scale1, visible. Independent read-only review:GO for
model metadata preservation only, not electrical or fabrication approval.

Fresh canonical audit after reopen:191modeled footprints,192model entries,
all files available, zero broken links; TP1-TP20 alone intentionally bodyless.
Working and canonical saved-file DRC:624unchanged findings, comprising
474unconnected,146rule/library and4schematic-parity findings;474errors and
150warnings. Reports: `PCB/_3d_completion_20261020/batch5-{working,canonical}-drc.json`.
This is not a clean DRC or a fabrication-ready board.

Native individual previews checked J8/J10 shroud/pins and bottom tail centres;
J3 body/tails; MOD2 top, six underside pins and side seating; L4 body/lead-frame
seating; K1/K3/K5 bodies and four lead centres. RSH1 body/force envelopes only
were checked. U9 top/index orientation and side seating were observed; board
occlusion prevented native individual12terminal qualification, which remains
an emitted-mesh check only. K1 preview did not qualify total installed height.
No mating connector, latch, drilling tolerance or solder-process acceptance is
claimed from these views. Preserve the drawing/sample-fit holds in each manifest.

MOD1 still visualizes two interface headers, not the XL4016 module/heatsink.
F1 visualizes the external-fuse-loop PCB header, not the offboard fuseholder.
J4's pin-map HOLD, cable mates and service envelopes remain outside this batch.

RSH1's existing draft sense-pad registration needs a separate electrical-library
review. Its body visualization must not be used as proof of sense-terminal fit.
Existing relay drilling, connector pin-map, supplier revision, thermal and rating
holds remain open. No routing, simulation, hardware or manufacturing release.
