# PCB-A physical pin-map closure

Current checkpoint: J2 Wurth691218410002; J3/J4/J6 common Wurth691137710002,
all synchronized to saved PCB. New small-block TOP-view pads1(0,0)/2(5,0),
1.3mm drills/2.6mm lands, pin1 respective positive/pin2PACK_NEG. Prior J3
Micro-Fit/J4XT30 mate maps are superseded. All223poses/609logicalpinnets and
native identity preserved. See [completed transfer](_connector_arm_standardization_20261101/status.md).
J3 needs inward placement correction; physical fit/hot qualification remain open.

## 2026-11-01 fixed terminal pin maps

Selected footprints are in project library `AMR_Terminals` and are synchronized
to the saved PCB; consult the [completed status](_connector_arm_standardization_20261101/status.md).
Unrotated PCB component TOP view: wire openings face +Y; pad1 is square and
left of pad2. Passive terminal contacts have no inherent polarity; this project
assignment and PCB/wire markings define polarity.

| Reference / contact | Net / function | Footprint-local X,Y mm | Finished PTH / copper land mm |
| --- | --- | --- | --- |
| J2.1 | DRIVE_SW_POS | 0,0 | 1.6 / 3.2 square |
| J2.2 | PACK_NEG | 7.62,0 | 1.6 / 3.2 round |
| J6.1 | HUB_5V_PROT | 0,0 | 1.3 / 2.6 square |
| J6.2 | PACK_NEG | 5,0 | 1.3 / 2.6 round |
| MOD1.1 | ARM_CONV_FUSED_POS, input+ | 0,0 | 1.3 / 2.6 square |
| MOD1.2 | PACK_NEG, input- | 5,0 | 1.3 / 2.6 round |
| MOD1.3 | ARM_7V5_UNSW_POS, output+ | 20,0 | 1.3 / 2.6 square |
| MOD1.4 | PACK_NEG, output- | 25,0 | 1.3 / 2.6 round |

J2 MPN691218410002: body X-3.81..11.43/Y-4.6..7.9 plus0.6mm left
interlock. Conservative fab envelope includes that tongue, with0.5mm courtyard.
Small block MPN691137710002: body X-2.5..7.5/Y-4..3.5,0.5mm courtyard.
MOD1 repeats that body at X+20mm (a PCB-A layout choice, not module geometry).
Each block has TWO electrical leads and no duplicate/mechanical pads. MOD1
combines TWO bodies/four leads under its existing symbol; assembly BOM must
count TWO blocks. Land diameters are engineering selections, not maker-mandated
pad diameters; finished-hole dimensions come from the drawings. No5.08mm
substitution on5.00mm lands.

[Drawing provenance](_terminal_simplification_20261101/selection-review.md):
2019 maker small-block drawing and2008 maker large-block component-view drawing
visually inspected; critical dimensions crosschecked against current2021/2024
datasheet text. Current torque instructions govern, not old catalog torque.
No supplier3D model is attached. Sample fit, PCB process, wire preparation,
clamped-joint vibration, current/thermal and fault coordination remain open.

## 2026-10-31 cost-migration source selections

Canonical J8 and J10 now select CONNFLY DS1013-20SSIB1-B-0 and
DS1013-40SSIB1-B-0 respectively, with matching new custom footprints. Native
readback and exported graph comparison preserve all original logical pins,
signals, symbol UUIDs and hierarchy. PCB artwork transfer is still pending.

**Project-defined physical numbering**, PCB component TOP view, unrotated
footprint: keyed slot on the lower long side (+Y); square pad1 at(0,0), pad2
at(0,2.54). Successive columns run rightward in2.54mm steps, odd pins on the
upper row and even pins below. Maker drawings define geometry but do not
number contacts; this is not a claim about a factory pin1 mark. The PCB's
project pin1 marking and this map govern the new harness drawing.

J8 uses the20-position DS1016-20MA2BB mate; J10 the40-position
DS1016-40MA2BB. These need new keyed ribbon/strain-relief harnesses, with
mating-face mirroring and wire-to-pin continuity verified. They are **not
drop-in Molex cable replacements**. Current, cable voltage drop, fit and
retention remain qualification gates; J9 battery-level safety loops unchanged.

New USB MOD3 is TPS56837RPAR:10 electrical leads, exact HotRod copper union,
no generic exposed pad. See [pin/land qualification](_cost_migration_20261030/library-qualification.md)
and [actual mask/paste review](_cost_migration_20261030/visual-review-20261031.md).
Branch F2–F9 use two same-number solder legs per fuse pole on Keystone3557-2;
neither repeated pad represents a separate electrical node.

## USB daughtercard checkpoint —2026-10-13

The independent `AMR_USB_Converter` project now has an actual22pad raw
TPSM63610 nominal maker land. Its J1/J2 are daughtercard-local references, not
PCB-A J1/J2: both are1720796 six-solder-leg/two-potential interfaces, with all
repeated pads checked against electrical poles. Input1=F8fused+,2=return;
output1=rawUSB to PCB-A U9,2=return. No direct hub or MOD3-control bypass.
PCB-A MOD3 remains four power nodes/two header interfaces. Local pin maps,
stencil coverage and nominal placement pass source checks; coded physical mates,
holes/joints/hot current/process remain HOLD. See [USB project](AMR_USB_Converter/README.md).

## Current checkpoint: 2026-10-12 component integration

The older statement below that all relay footprints are blank is superseded:
K3/K5 now use local ACP331 DRAFT footprints; K1 has a held round-hole placement
draft, not qualified fit. J2 six-leg and J8/J10 C-Grid20/40 nominal footprints
are now assigned using visually inspected maker drawings. J4 has a remapped
legacy XT30 MAP_HOLD draft; verify exact revision/factory polarity before use.
MOD1/2/3 now have two-header power-interface footprints, not raw module lands.
MOD2 has exactly four PCB-A logical power pins; obsolete NC5/6 placeholders
removed. Real pin ends, board pads and placement are unchanged. Raw i1C pins3/5
enable/trim belong on the supported converter daughtercard, not PCB-A connectors.
The [Orin daughtercard](AMR_Orin_Converter/README.md) now has the supplied-maker
rev6 nominal recommended TOP-view raw6-pin land;1.6mm drill/3mm pad are proposed,
not qualified. Datum raw3=(0,0):1=(0,12.70),2=(0,7.62),4=(20.32,0),
5=(20.32,10.16),6=(20.32,20.32), allmm. Raw3 enable fitted0R→localreturn;
raw5 trim intentionalNC/default12V. The PCB-A four-node boundary is unchanged.

F1 now uses a separate external-positive-fuse-loop version of the six-leg Phoenix
header: three pad1 legs RAW+, three pad2 legs FUSED+, two unnetted mounting holes.
Neither pole is PACK_NEG. Fuse0498030.M and supported holder04980900ZXT are
external, not PCB solder lands. Header/mate/fuse/holder/harness/lugs are separate
assembly items. Coding, hot ampacity, mounting, cover and guarded unfused-path
qualification remain HOLD; [F1 evidence](_physical_closure_20261010/f1-mounting.md).
See [physical evidence](_physical_closure_20261010/connectors.md) and
[converter boundary](_physical_closure_20261010/converters.md). Raw daughtercards
and all physical qualification remain unfinished. See
[current component closure](PCB_A_COMPONENT_CLOSURE.md). Nominal package
assignment is not contact-duty, connector-ampacity or fabrication approval.

Date: 2026-10-09, updated2026-10-10. Source/drawing and logical-symbol work only.
This closes the stated relay terminal identities and nominal geometry, NOT load
qualification, purchasing, final footprints, routing or fabrication readiness.
This report supersedes the earlier CP/CPH drawing hold in the India selection
register. Updated2026-10-10: user approved separate CP1a-12V / ACP331 relays
for BOTH K3 and K5. [Common relay update](PCB_A_COMMON_RELAY_UPDATE.md) records
the new coil budget. Native K1/K3/K5 are now pin-complete A/B-unit relays;
footprints remain blank. CPH evidence is historical. See
[integration and switching review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md).

## 1. Evidence and coordinate convention

- K1: [Panasonic CB catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf),
  ASCTB220E202410, printed p7 / PDF page8. Retained in
  `_relay_selection_20261009/cb.pdf`; enlarged pattern in
  `_physical_maps_20261009/cb-pattern.png`.
- K3 and approved K5: [current Panasonic CP catalog](https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf),
  ASCTB225E202409, printed p5 / PDF page6, explicitly separate Form-A pattern.
  [Exact ACP331 DXF](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acp331.dxf)
  title identifies ACP331 / CP1a-12V, drawing date2012-07-02.
- Historical K5 option: [exact-listed ACPP341 DXF](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acpp341.dxf),
  dated2012-07-02, Form-A family title ACPP3-square-1 / CP1aH-square-12V;
  [current exact-part CAD metadata](https://industry.panasonic.com/global/en/downloads?part_no=ACPP341&small_g_cd=117&tab=cad)
  identifies this filename. [Current CPH catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cpp.pdf)
  ASCTB226E202409 p4 corroborates functions, but its shared Form-C pattern
  alone does NOT establish Form-A terminal count. Exact DXF shows five legs,
  including duplicate NO, and NO NC-position dummy terminal.

Both exact DXFs are saved, hashed and rendered under `_physical_maps_20261009/`.
Public ordinary downloads only; no registration/authentication was performed.
The old CAD revision remains a sample-fit/current-revision verification caveat.

All manufacturer coordinates below use bottom view, COM-centre datum(0,0),
+X right and +Y up. A top-view footprint must be mirrored. Selected convention:
keep drawing up-direction, mirror Cartesian X, then convert to KiCad's
down-positive Y: **(xKiCad,yKiCad)=(-xBottom,-yBottom)**. This is not copying
bottom-view coordinates unchanged. Rotations must preserve this pad/net map.

## 2. K1 master relay — CB1a-T-P-12V / ACB36101

| Maker terminal | Function / existing net | Bottom centre mm | Top KiCad centre mm | Manufacturer opening X by Y mm |
| --- | --- | --- | --- | --- |
| 30 | COM / PACK_FUSED_POS | 0,0 | 0,0 | 2.6 by1.4 |
| 87 | NO / MASTER_CONTACT_OUT_POS | 17.9,0 | -17.9,0 | 1.4 by2.6 |
| 86 | Project coil positive / MAIN_CTRL_FUSED_POS | 9.5,8.4 | -9.5,-8.4 | 2.6 by1.4 |
| 85 | Project coil low / K1_COIL_LOW | 9.5,-8.4 | -9.5,8.4 | 2.6 by1.4 |

Four terminals; no87a. The coil-column X is17.9 minus8.4=9.5, NOT9.9 from
the Form-C-only8.0 dimension. 85/86 polarity is our unsuppressed-coil convention,
not a claim that the unsuppressed part has an internal diode.

**K1 footprint held:** maker pattern uses rectangular openings. Do not silently
replace them with nominally equal oval slots. PCB Power must confirm a suitable
manufacturable opening/pad arrangement and fit. Body26 by22 by25mm; exact Y
registration was not numerically anchored in the catalog. No K1 footprint was
generated or assigned by this pass.

## 3. K3 drive and K5 arm relay maps

The following IDs belong to the PROJECT, not Panasonic terminal numbering.
Current approved K3 and K5 use the SAME four-leg CP footprint with four unique
pad numbers. Neither has an NC terminal or duplicate NO leg.

| Project pad | Function | Bottom centre mm | Top KiCad centre mm | K3 net | K5 net |
| --- | --- | --- | --- | --- | --- |
| 1 | Coil positive, bottom-left convention | 2.7,-4.5 | -2.7,4.5 | DRIVE_ESTOP_OK_POS | ARM_ESTOP_OK_POS |
| 2 | Coil low, bottom-right convention | 8.7,-4.5 | -8.7,4.5 | K3_COIL_LOW | K5_COIL_LOW |
| 3 | COM | 0,0 | 0,0 | DRIVE_FUSED_POS | ARM_7V5_UNSW_POS |
| 4 | Vertical NO leg | 10.7,0 | -10.7,0 | DRIVE_SW_POS | ARM_RELAY_OUT_POS |

Both selected relays have FOUR physical pads. Their vertical contact openings
are0.9X by2.0Y; coil holes diameter1.3mm.
Catalog opening tolerance+0.1/0 and position tolerance+/-0.1mm require an actual
fabrication tolerance review. They are not a current-capacity calculation.

Historical CPH option, NOT current K5: its fifth leg is an internally common
horizontal NO at bottom(9.8,3.5), top(-9.8,-3.5), also project pad4. The retained
CPH candidate has vertical COM/NO openings0.9X by2.5Y and extra horizontal NO
opening2.0X by0.9Y. A future CPH migration must connect both NO legs to the same
output net; do not reuse its footprint for CP or alter its correct archived slots.

Exact legacy CAD nominal body bounds relative COM: X[-1.6,12.4], Y[-6,7]
bottom view; top KiCad X[-12.4,1.6], Y[-7,6]. Bounding boxes represent the
nominal14 by13mm body; R1 rounded corners are not detailed in candidate Fab.

## 4. Isolated KiCad candidates — NOT assigned

`_physical_maps_20261009/Candidates_REVIEW_ONLY.pretty/` contains:

- `Panasonic_CP1a_ACP331_REVIEW_ONLY.kicad_mod`
- `Panasonic_CP1aH_ACPP341_REVIEW_ONLY.kicad_mod`

KiCad9.0.6 parsed both and matched every pad ID, position and drill to
`candidate-map.json`. `relay-candidates-UNCONNECTED.kicad_pcb` is an isolated
unconnected preview, NOT PCB-A. `relay-candidate-preview.png` is a diagnostic
top-view pad diagram, not placement/routing. The candidates have no 3D model.
These retained previews show the earlier CP/CPH comparison, not the newly
approved CP/CP pair. Only the four-leg ACP331 candidate applies to both K3/K5.

Copper sizes/contact annuli and0.5mm courtyard margin are proposed inputs only.
Slot process, finished tolerances, soldering/current/temperature, body clearance,
sample fit and installed CAD revision remain open. No manufacturing approval
follows from parsing a footprint. The native K/L split has been replaced by ONE
four-pin, two-unit symbol per K1/K3/K5, with all coil pins included and footprints
still unassigned. L1-L3 are retired representations, not purchased inductors.

## 5. Connector physical numbering — not yet released

| Native reference | Exact candidate / installed library research | Current closure |
| --- | --- | --- |
| J1 | AMASS XT60PW PCB family | HOLD exact suffix/sex, battery mate and polarity drawing |
| J2 | Phoenix1720796 +1777833 | HOLD6 solder pins for2 potentials, physical grouping and fab drawing |
| J3 | Molex43650-0215, installed Micro-Fit vertical footprint | Exact library identity found; HOLD manufacturer peg/pin/mating-view verification |
| J4/J11 | Orin carrier dependent | HOLD exact carrier power and dry-contact interface |
| J6 | Molex39-28-1023 /5566-02A | Exact family candidate found; HOLD drawing visual and cable-side orientation |
| J8/J10 | Molex90130-1120/-1140,20/40 positions | Family drawing identified; HOLD local visual pad/cavity closure and exact custom footprint |
| J9 | Molex39-30-1080 /5569-08A2 | Correct PEG version found, NOT flange A1; HOLD visual maker numbering and both-end cavity map |
| J5/J7 | Retired / DNP | No new populated connector |

Important J9 finding: installed A2 candidate numbers one PCB row1,2,3,4 and
the other5,6,7,8, not generic odd/even rows. Positions are X0/4.2/8.4/12.6,
Y0/5.5; peg holes(0,-7.3)/(12.6,-7.3), diameter3mm. These are LIBRARY
inspection facts only, pending manufacturer drawing visual confirmation. Do not
shuffle P4 nets/cavities by visual symbol order or assume plug wire-entry view
equals mating view. Both-end harness tables must explicitly state the view.

Molex manufacturer drawing documents identified through distributor links:
[J9 55690002-SD PSD000 revA](https://www.farnell.com/cad/2619709.pdf),
[J6 drawing](https://www.farnell.com/cad/2169830.pdf),
[C-Grid series SDA-90130 PSD001 revCA6](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90130/901301210_sd.pdf).
Text retrieval succeeded; local PDF retrieval timed out, and browser-tool
screenshots did not deliver inspectable pixels. The drawings remain HOLD, not
verified from inaccessible images. Related Micro-Fit metal-clip variants are NOT
a substitute for43650-0215 plastic-peg geometry.

Preserve J8.17/.18 floating EOL pair on PCB-C; J10.39 is PCB-B LOCAL3V3,
not PCB-A LOGIC_3V3. J9 battery/coil loops remain mechanically distinct from
logic harnesses. Future five-wire pack interface is still RESERVED/UNCONNECTED.

## 6. Checks and smallest next implementation

Fresh full-root export/ERC: PASS195 components/135 named nets/0 violations;
exact source hashes and component/net graph unchanged versus India checkpoint.
Drawing render initially rejected an INSERT; resolved only after proving it was
an empty identity block. Final render handles all geometry present. Candidate
parser checks PASS; current-context memory validation remains FAIL from stale
snapshots and was NOT rebaselined. Software-only evidence; no simulation/hardware.

Independent review caught CP/CPH vertical-slot conflation in the initial K5
candidate: corrected from2.0 to2.5mm, increased proposed copper accordingly,
and regenerated/rechecked previews. Final review result is recorded in the
task packet and build log.
Subsequent2026-10-10 logical integration PASS:192 components/135 named nets/ERC0;
explicit remap preserves all electrical memberships and endpoints. Fresh affected
pages and close views inspected. Actual duty/thermal/suppression qualification
remains open; see the switching review. Connector physical adoption can proceed independently
only when exact drawings/mating views are inspectable. All A01/A03/A04/A08
rating, interface and procurement gates remain open.
# 2026-11-01 J3/J4 fixed-terminal update

Current schematic: J2 Wurth691218410002, J3/J4/J6 Wurth691137710002.
J3 and J4 now use the same project small-terminal footprint as J6:
component TOP view, pad1(0,0), pad2(5,0), wire entry +Y,1.30mm PTH,
2.60mm lands. Pin1 is the respective positive output, pin2 PACK_NEG.
J3=ARM_PWR_OUT_POS, J4=ORIN_PWR_POS, J6=HUB_5V_PROT; use destination/voltage
labels and strain relief. No Micro-Fit/XT30 mate is required for J3/J4.
J3/J4 PCB transfer pending; do not infer physical completion from source fields.
See [current checkpoint](_connector_arm_standardization_20261101/status.md).
Older J3/J4 connector-family entries below are historical, not current selection.

