# PCB-A relay symbols and switching/suppression review

User scope: complete switching-duty/suppression checks and relay-symbol integration.
Source-only implementation; no energized tests, motion, purchases or fabrication release.

Primary electrical integrator is sole writer: native01/03/04 schematics and
AMR_Power.kicad_sym; new `_relay_integration_20261010/` helper/evidence; relevant
PCB selection/map/status docs, build log and project tracker. Electrical lead
relay_selection_lead researches duty/suppression read-only; relay_selection_safety
independently reviews failure cases and final symbol/net/visual evidence. No recursive delegation.

## Authority and preconditions

Approved K3/K5 are separate CP1a-12V / ACP331 relays; conditional K1 is CB1a-T-P-12V /
ACB36101. Preserve hardware emergency loops, motion-permission separation, active-high
power-inhibit defaultLOW, all connector allocations, firmware-deferred behavior.
Logical integration does NOT close unknown switching/release/thermal/fabrication ratings.

Primary checked local eeschema/pcbnew/kicad processes absent and project lock files
absent. Created fresh `PCB/AMR_Power_Safety_A/backup-before-relay-symbols-20261010/`;
all14 native file backup SHA256s match. A user editor-closure question was also sent.
No active editor is bypassed. Unexpected concurrent native changes stop implementation.

## Intended changes and acceptance

- One physical relay ref with two units per oldK/L pair: A contact, B coil.
- K1 oldcontact1/2 ->30/87, oldL1.1/.2 ->86/85; CP K3/K5 oldcontact1/2 ->3/4,
  oldL2/L3.1/.2 ->1/2. These CP IDs are project-owned, not maker automotive numbers.
- Preserve every electrical pin endpoint, wire, net label, junction, hierarchy,
  component not part of this remap and existing instance UUID. Update nearby coil notes.
- One relay BOM entry each, no separate L1-L3 purchases. Footprints stay blank/HOLD.
- Fresh root netlist/ERC normalized through explicit remap; fresh changed-sheet
  PDF/full-page and close-view inspection. Record before/after source identity.
- Complete source-only duty/suppression screens; leave actual measured duty,
  inductance/energy/release/contact rating gaps open rather than inventing data.

## Applied result

Only native01/03/04 plus AMR_Power.kicad_sym changed. Each relay has a contact
unitA and coil unitB, exact selected Value/MPN, hidden UNQUALIFIED metadata and
blank footprint. Existing geometry and UUIDs retained. Coil referencesL1-L3
retired; native notes refer to K1B/K3B/K5B. Root and ten other native files
byte-identical. No driver/suppressor substitution, fuse change or behavior change.

Normalized membership and endpoint verification PASS:195->192 components,
135->135 named nets, ERC0->0. Primary inspected freshly exported PDF pages2/4/5
and MCP close views of every affected contact/coil. No changed-item overlap
found; visual review is hash-bound in `visual-review.json`, not inferred from ERC.
Untouched pages are outside the fresh visual scope.

Source-only contact-duty, polarity, coil/static-current and transient-path screens
are complete in `PCB/PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md`. Physical
qualification remains HOLD: no actual-load waveforms, exact coil energy/release
or mushroom DC inductive model/rating. Panasonic's >=24V zener guidance is not
demonstrated by SMAJ18CA; both native TVSs remain TBD. No thermal/rating approval.

## Exact reproducible checks

From repository root, using KiCad9.0.6 and Miniconda Python:

```powershell
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml -o PCB/_relay_integration_20261010/after.xml PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json -o PCB/_relay_integration_20261010/after-erc.json PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export pdf -o PCB/_relay_integration_20261010/after.pdf PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export bom --fields 'Reference,Value,Footprint,MPN,Qualification,${QUANTITY}' --labels 'Reference,Value,Footprint,MPN,Qualification,Qty' -o PCB/_relay_integration_20261010/after-bom.csv PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_sch
& 'C:/Users/Kartik/miniconda3/python.exe' PCB/_relay_integration_20261010/verify_integration.py
pdftoppm -f 2 -l 2 -r 150 -png -singlefile PCB/_relay_integration_20261010/after.pdf PCB/_relay_integration_20261010/sheet01
pdftoppm -f 4 -l 4 -r 150 -png -singlefile PCB/_relay_integration_20261010/after.pdf PCB/_relay_integration_20261010/sheet03
pdftoppm -f 5 -l 5 -r 150 -png -singlefile PCB/_relay_integration_20261010/after.pdf PCB/_relay_integration_20261010/sheet04
```

All exports, normalized checks and renders PASS. Prepare helper emitted an
apply_patch diff; only primary applied it after backup/editor checks.
Native BOM PASS: one quantity1 entry per K1/K3/K5, expected MPNs and UNQUALIFIED
metadata, no separate L1-L3 entries, footprints blank. CSV is verification
evidence, not an ordering BOM. Cached relay definitions match the custom library
exactly (check now included in verify_integration.py). Independent final review
is recorded below.

Final focused checks (all PASS):

```powershell
& 'C:/Users/Kartik/miniconda3/python.exe' -m py_compile PCB/_relay_integration_20261010/prepare_patch.py PCB/_relay_integration_20261010/verify_integration.py
& 'C:/Users/Kartik/miniconda3/python.exe' agent_harness/software/validate_harness.py
& 'C:/Users/Kartik/miniconda3/python.exe' agent_harness/software/run_static_contract_checks.py
git diff --check -- PCB/PCB_A_COMMON_RELAY_UPDATE.md PCB/PCB_A_PHYSICAL_PIN_MAPS.md PCB/PCB_A_INDIA_PARTS_SELECTION.md PCB/PCB_A_RELAY_DRIVER_SELECTION.md PCB/PCB_A_LAYOUT_ISSUE_REGISTER.md PCB/PCB_A_KICAD_BUILD_LOG.md docs/project/AMR_project.md
```

Harness16 scenarios PASS; static contracts PASS. Focused whitespace check PASS
(Git warned project tracker LF may become CRLF; no whitespace errors).

Context snapshot validator has existing stale-source failures; no blanket refresh
is authorized. No firmware/runtime/hardware work. Simulation/hardware NOT RUN.

## Manufacturer evidence retained

Public Panasonic users guide ASCTB237E202506 retrieved with Invoke-WebRequest
(no browser/authentication). Saved `_relay_integration_20261010/panasonic-usersguide.pdf`,
SHA256 `d01f1d8e167ecd533aaeff670ce2fc8d7a0784a0d14a9732e06c70477d852244`.
Primary rendered and inspected printedp3 / PDF page3 section19, confirming the
>=24V zener recommendation for12V coils and the suppression/release-life warning.
The native D4/D7 remain generic bidirectional TVS TBD, not assigned SMAJ18CA.

```powershell
Invoke-WebRequest -Uri 'https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_usersguide.pdf' -UseBasicParsing -TimeoutSec 20 -OutFile PCB/_relay_integration_20261010/panasonic-usersguide.pdf
Get-FileHash PCB/_relay_integration_20261010/panasonic-usersguide.pdf -Algorithm SHA256
pdftoppm -f 3 -l 3 -r 150 -png -singlefile PCB/_relay_integration_20261010/panasonic-usersguide.pdf PCB/_relay_integration_20261010/panasonic-usersguide-p3
```

PASS retrieval/hash/render and visual paragraph inspection. Exact CB, CP,
Littelfuse, Vishay and onsemi primary sources are linked in the review.

## Independent final review

relay_selection_safety: no material actionable defect, scoped logical-integration
PASS. Reviewer independently matched native hashes, all135 normalized old/new
net memberships, cached/library definitions, four-pin maps, native BOM quantities
and blank footprints/UNQUALIFIED fields. Three changed full pages and six fresh
MCP contact/coil close views show no changed-item overlap or clipping. Printed
users-guidep3 directly inspected; suppression and negative gate-feed/NC/simultaneous
release holds correctly retained. Physical qualification/fabrication still HOLD.
No additional native edits followed that review.
