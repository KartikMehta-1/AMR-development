# USB startup guard and capacitor continuation

2026-10-13. User: "march on towards the next task" after the USB RevB checkpoint.
Source-only engineering and native drafts are authorized; no purchase, energizing,
runtime, firmware, motion or fabrication release. Existing dirty work is preserved.

## Scope and ownership

- Electrical lead `pcb_electrical_review`: ONLY
  `PCB/_usb_startup_20261013/startup_design.md`; startup/partial-brownout proposal
  with maker limits, exact part/pin map, interaction/load analysis and held risks.
- Primary: native candidates, backups, maker assets, checks and canonical docs.
  Select a source-supported 100 nF capacitor alternate independently of the lead.
- Independent review: one bounded review of the final changed control detail if
  available. Missing review is disclosed, not interpreted as a pass.
- No recursive delegation or shared-file writes by the worker. New draft
  references are local, not permission to overwrite main-board references.

## Fixed intent and gates

Normally ON while supplies/protection are healthy; active-high service OFF;
return ON after STM reset subject to no latched U9 fault. No new physical switch,
motion permission, connector pin or fuse/current increase. Keep F8→converter→
U9→RSH4→hub. Main PCB-A control circuit and R45=33.2k remain unchanged.

RevB source SHA f471189b4c27d7dc859cab7d7a87b54608ce9442cd3213a9e8f4f87256c3c711;
converter schematic SHA fe82127a576651422ba617b88571c74552594e8d042235eef44fa5a0531c3862.
Reviewed USB board SHA76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820,
main board SHA910f61273194a41ff3c50aa7774237441131c3b74c5be3b3c3cf2036776e2aa4.
Prior work packet and primary review remain dated evidence, not current release.

Required before native edits: absent editor/lock, verified saved-byte backup,
source-supported selected package/pin map, intended graph delta, fresh netlist/
ERC/render and changed-page visual checks. Keep static accuracy/Schmitt/ICC,
input backfeed/fault range, dynamic fault energy and physical qualification
distinct from startup progress. A simple supervisor cannot be assumed to clamp
a push-pull gate output through 100Ω without current/voltage analysis.

User has delegated detailed electronic choices and requested only genuinely
necessary questions. The engineering default is a separate source draft until
complete protection review, not immediate main-board integration.

## Native guard implementation plan

Goal: create a separately editable six-part startup detail from the lead's
`PCB/_usb_startup_20261013/startup_design.md`, not a source-closed main circuit.
Primary implements inline; the lead's owned report remains unmodified.

- [x] Add a read-only graph/corner checker; demonstrate that the existing RevB
  netlist lacks the supervisor/open-drain guard before authoring the new detail.
- [x] Add `Startup_Detail/PCB_A_USB_Startup_DRAFT.kicad_sch`, portable local
  symbols/project/table and a patch-emitting helper. Six physical parts:
  U4 TLV803EA24DCKR, U5 74AUP1G07GW,125, R15 150k, R16 220k, C1/C2 100nF.
  X1/U9 are excluded existing endpoints. REF_2V5 powers both ICs; U4 RESET and
  U5 open-drain output share GUARDED_EN with the pull-up/pull-down. U5 input is
  stiff RevB USB_ALLOW; do not connect the old 100ohm path in parallel.
- [x] Export fresh XML/ERC/SVG, run exact graph/MPN/pin/nominal footprint checks
  and reproduce the conditional HIGH/LOW/load intervals. Inspect full page and
  normal-zoom close views. No board or routing is created for the guard.
- [x] Request one focused independent read-only review if available; report
  its actual status. Align current converter selection/checkpoint documentation.

Ruling: draw the guard as an isolated engineering proposal despite the supplier
data gaps, with those gaps visible on the sheet and in its README. This provides
reviewable wiring without treating conditional calculations as guarantees.
If that distinction is lost, an unqualified startup circuit could be integrated;
therefore main integration, copper and fabrication remain explicitly blocked.
Preserve all previous native/history files. No commits, purchases or hardware
actions are part of this bounded continuation.

Review focus: intermediate U5 input leakage, supervisor leakage at actual2.5V,
below0.7V/open/backpowered rail, fast-collapse/stored EN charge, and correct
open-drain wiring without a parallel push-pull driver. Static RevB comparator/
Schmitt/ICC and output fault-energy gates remain independent.

## Implemented checkpoint and evidence

- Canonical converter C8 changes onlyMPN/Datasheet/Procurement specification
  hidden fields, nowKEMET C0805C104K5RACTU. Verified saved-byte native backup
  precedes the edit. SchSHA497ff5df2f7d84ffb007317a6e938c0609674acf5f916307ce071fc180af798b;
  boardSHA unchanged76e33cea48dfcd2c92a463d55cca3d52b4f22e22c3186941928717bf26dff820.
 17components/12nets; graph/value/footprint/UUID and board byte-preserved.
- New startup detail6physical+2excluded contexts/5nets/ERC0. Native
  schSHAbb800135a67613b775d9244954d4669547070e39c68187da6680919381a214fb;
  local symbol librarySHA48b7fb4a162bd849323f580bd4a5487dcec7bec374b7d7cc00190cfe993f93c1.
  IC pins/types, nominal footprint numbering and four complete signal graphs
  checked. There is one intentional U5NC singleton and no guard board/copper.
- Lead report correctedSHA5983fa3d0c22ad483561d3d885f1d15e68062009d39e7974c1dbea480f24556c.
  Independent endpoint enumeration reproduces conditional HIGH1.353729..1.618290V;
  clamp-load screen below15µA. Unknown terms remain HOLD, not implied maxes.
- Source-test RED against existing `protection-revb.xml`: assertion guard
  topology absent/incorrect. First attempt used an incorrect XML filename and
  errored before that actual RED; not counted as a regression test.
  The exported candidate uses KiCad's automatic `unconnected-(U5-NC-Pad1)` name;
  checker now checks singleton isolation rather than assuming framework naming.
- First below0.7V assertion exposed different injection budgets: report's
 0.498435V uses0.85µA and excludes unknown supervisor;1.2µA yields0.529521V.
  Combined base+additionalIoff+U9 held-low screen0.145557V also excludes unknown
  supervisor. Lead clarified its owned report; helper stores both screens.
- New-sheet footer/title clipping repaired after a verified native/XML backup.
  Only four note coordinates and title revision changed; normalized native and
  before/after XML graphs equal. Fresh final native export visually inspected
  full-page plus close circuit, including notes, both bypasses and endpoint roles.
  Primary visual PASS. Converter fresh overview plus left/right close views PASS.
  Other main/Orin pages were not re-reviewed and no whole-project pass is claimed.
- Fresh checkers verify main Sheet06/main board, frozen RevB and converter/Orin
  boards unchanged. Main R45=33.2k and connector/control/current paths preserved.
  No new architecture contract, runtime, firmware, fuse/current or motion change.
- Maker PDF actual pin drawings inspected. Network sandbox blocked initial
  downloads; narrow public-maker fetch escalation succeeded. No auth/browser
  callback was used. Exact MPN/India cache-versus-live uncertainty documented.

## Commands and actual results

All commands are source-only; KiCad9.0.6 at `C:/Program Files/KiCad/9.0/bin/`
and Python at `C:/Users/Kartik/miniconda3/python.exe`.

- `kicad-cli sch export netlist --format kicadxml --output PCB/_usb_startup_20261013/cap-converter.xml PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch` —PASS.
- `kicad-cli sch erc --format json --output PCB/_usb_startup_20261013/cap-converter-erc.json PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch` —PASS,0findings.
- `kicad-cli pcb drc --format json --schematic-parity --output PCB/_usb_startup_20261013/cap-board-drc.json PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pcb` —PASS0geometry/0parity;50unconnected, NOT routed.
- `kicad-cli sch export svg --output PCB/_usb_startup_20261013/cap-converter-svg/ PCB/AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_sch` —PASS; fresh full/close PNGs rendered withfitz and inspected.
- `python PCB/_usb_startup_20261013/verify_cap_selection.py` —PASS; saved `cap-source-checks.json`.
- `kicad-cli sch export netlist --format kicadxml --output PCB/_usb_startup_20261013/startup.xml PCB/_usb_startup_20261013/Startup_Detail/PCB_A_USB_Startup_DRAFT.kicad_sch` —PASS.
- `kicad-cli sch erc --format json --output PCB/_usb_startup_20261013/startup-erc.json PCB/_usb_startup_20261013/Startup_Detail/PCB_A_USB_Startup_DRAFT.kicad_sch` —PASS0findings.
- `kicad-cli sch export svg --output PCB/_usb_startup_20261013/startup-svg/ PCB/_usb_startup_20261013/Startup_Detail/PCB_A_USB_Startup_DRAFT.kicad_sch` —PASS; final full/close PNGs rendered and inspected.
- `python PCB/_usb_startup_20261013/verify_startup.py` —PASS conditional/source checks, qualification HOLD; saved `startup-source-checks.json`.
- Complex native/XML normalization check —PASS graph preserved, only five presentation fields changed.
- `python agent_harness/software/validate_context_memory.py` —FAIL22stale listed sources; required current role/skill/task sources refreshed manually. No blind snapshot rebaseline or personal-memory update.

KiCad emits optional Documents/KiCad/HKCU setup permission messages in this host
sandbox but completes the requested exports with exit0 and fresh checked files.
No host configuration/registry permission workaround or clearance waiver added.
Whole robot suite/build/simulation/hardware tests NOT RUN: no robot software
changed; electrical source checks do not establish physical readiness.

Independent final review completed under `startup_review` (read-only).
Changed-source wiring/identity and full-page/close readability gates PASS;
coverage and exclusions are recorded in
[`independent-review.md`](../../../PCB/_usb_startup_20261013/independent-review.md).
Both Low findings were corrected in the current README/checker/evidence JSON:
the buffer OFF sink screen includes allocated supervisor leakage (17.4704µA),
and the REF=0.2V conditional EN screen is distinguished from held zero
(0.264476V versus0.145557V). The sink correction was tested RED then GREEN.
Fresh cap/startup checkers PASS after the fixes; native hashes remain unchanged.
The lead report remains dated historical evidence; current README/checker
explicitly supersede the two calculations. Qualification remains HOLD; no main
integration, routing, hardware validation or manufacturing release is claimed.
