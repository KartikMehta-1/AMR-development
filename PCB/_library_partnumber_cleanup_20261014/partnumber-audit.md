# PCB-A part-number audit and metadata proposals

2026-10-14. Electrical specialist, bounded read-only design audit. The only authored
files are this report and `partnumber-audit.json`; no native KiCad files, shared
documents, global configuration or hardware state were changed.

## Result and coverage

The fresh native `before-bom.csv` and approved exported netlist each cover 215
components. The netlist contains 146 nets. There are 71 components with an MPN:
45 use only `Manufacturer Part Number`, 23 use only `MPN`, and three use both
with equal identifiers. The other 144 lack both fields. Warnings therefore include
substantial real selection gaps; alias normalization alone cannot close them.
Attribution to current board properties or synchronization remains the coordinator's
native-tool check.

The 144 missing identifiers partition exhaustively into 120 physical selection
items, 20 copper test pads and four intentional unassigned reservations. The
physical items are 34 capacitors, 67 resistors, two green LEDs, eight ICs, eight
transistors and the retained MOD1 assembly. JSON records every reference's current
Value/Footprint and a proposed update or explicit no-assignment/hold disposition.
It identifies117 maker-supported metadata proposals and two LED candidate leads;
MOD1 remains an installed-module identity hold. The follow-on closes C3/Q12 exact identifier
dispositions as described below. Nominal package compatibility does
not close process, polarity, effective-capacitance or hot ratings.

## Proposed metadata only

- Normalize `MPN` and `Manufacturer Part Number` to the same exact identifier;
  retain manufacturer, packing/package suffixes and existing useful custom fields.
  New procurement fields must be hidden. `MfgName` was absent from the exported
  netlist and BOM; inspect actual board aliases before synchronizing `Manufacturer`.
- J4's current long field includes prose: `XT30PW-M legacy V1.2 only; NOT M30`.
  Proposed normalized identifier is `XT30PW-M`, with the legacy V1.2/NOT M30
  constraint retained separately and the current factory-polarity/fit/mate HOLD
  preserved. This is not approval to use a different XT30 variant.
- Existing fuse, relay, converter and connector references can describe assemblies.
  Preserve all holder/mate/external fuse fields and quantities. In particular,
  F1's local header is not the external fuse; F2-F9 require fuse elements and
  Keystone3568 holders. MOD1's two Phoenix interfaces are not its module MPN.
- Test pads TP1-TP20 are copper features with no fitted purchased part. K2,
  RPRE1, J7 and J11 remain unassigned reservations; do not insert placeholder
  MPNs or footprints to remove warnings.

The 67 resistor candidates follow manufacturer order coding: CRCW0805 for
ordinary 1% resistors, CRCW2512 for the four VBUS limiter resistors, and TNPU0805
for the seven 0.1% resistors. Each retains the exact numeric value and package.
The [CRCW datasheet](https://www.vishay.com/docs/20035/dcrcwe3.pdf) and
[TNPU datasheet](https://www.vishay.com/docs/28779/tnpue3.pdf) establish the
respective package, tolerance and ordering-code choices. Individual supplier
orderability was not checked. R47/R48/R49 have 0.1% Values but inherited 1%
procurement text; proposed text uses 0.1% and preserves their Values.

The ordinary capacitors have maker-supported exact candidates preserving
capacitance/package: [100nF50V0805](https://yageogroup.com/download/specsheet/C0805C104K5RACTU),
[4.7uF25V1206](https://search.kemet.com/component-documentation/download/specsheet/C1206C475K3RACTU),
[1uF25V0805](https://search.kemet.com/component-documentation/download/specsheet/C0805C105K3RACTU),
[10uF25V1206](https://search.kemet.com/component-documentation/download/specsheet/C1206C106K3RACTU),
[10nF50V0805](https://search.kemet.com/component-documentation/download/specsheet/C0805C103K5RACTU),
and [1uF50V1206](https://product.tdk.com/en/search/capacitor/ceramic/mlcc/info?part_no=C3216X7R1H105K160AB).
Higher voltage candidates satisfy recorded minimum-voltage procurement floors;
existing Value annotations stay unchanged. C16/C17 effective capacitance and
all candidate body-height/assembly checks remain HOLD.

All eight missing IC identifiers have exact order/package proposals: U1/U2/U7/U8
[INA226AIDGSR](https://www.ti.com/product/INA226/part-details/INA226AIDGSR), U3
[LM2596SX-5.0/NOPB](https://www.ti.com/product/LM2596/part-details/LM2596SX-5.0/NOPB),
U4 [AP2112K-3.3TRG1](https://www.diodes.com/assets/Datasheets/AP2112.pdf), and
U5/U6 [TPS2553DBVR-1](https://www.ti.com/product/TPS2553-1/part-details/TPS2553DBVR-1).
The selected voltage/package/function remain unchanged; SX denotes packaging
for the fixed5V LM2596. The TPS2553 `-1` latch-off suffix must remain. Current TI
tps2553.pdf covers both TPS255x and TPS255x-1, so its existing URL is valid.

## Unresolved selection and physical holds

- C3: current proposal is Panasonic **EEUFR1H100**, superseding the rejected
  Nichicon UPW1V100MDD EOL candidate. The exact maker model remains in its current
  model list; the [FR-A datasheet](https://industrial.panasonic.com/cdbs/www-data/pdf/RDF0000/ABA0000C1259.pdf),
  dated01-Sep-2025, pp1/3/6 establishes10uF50V ±20%, nominalD5xL11mm,
  straight-lead pitch2mm/d0.5mm, and5000h at105C. This meets the original>=35V
  procurement floor while preserving the original Value and D5/P2 footprint.
  Use the unsuffixed straight-lead base code: B/H taped versions form leads to
  5mm/2.5mm pitch and are not substitutes. Exact shipment quantity is not frozen
  from the model page's incomplete packing text/placeholder endurance0. Current
  catalog presence/no discontinued notice observed is the lifecycle evidence;
  it is not a future supply guarantee. Sample fit/polarity, height, ripple,
  thermal and lifetime qualification remain HOLD.
- Q12: exact current maker order code is **PMV20XNER**, replacing the unconfirmed
  legacy `PMV20XNE,115` proposal. [Nexperia's current table](https://www.nexperia.com/chemical-content/PMV20XNE.html)
  gives12NC934068845215/typePMV20XNE/SOT23(TO-236AB)/StateRFS/MSL1,
  report generated2026-10-06; its product page statesProduction. Specific reel
  count/diameter were not fetched and are not asserted. Existing Value,
  SOT23/G1S2D3 assignment and receiver-corner HOLD remain unchanged.
- MOD1: REES52 RS1884 is the recorded supplier assembly identity; XL4016E1
  names the regulator family/chip. Actual board revision/terminal/thermal limits
  remain unverified. Preserve supplier SKU and interfaces separately; no invented
  module MPN is proposed.
- D6/D9: Lite-On LTST-C170KGKT is a candidate lead only. The earlier claim of
  primary-backed0805/2x1.25mm dimensions overstated the evidence: the primary-host
  search-index snippet named the part/green color and a Package Dimensions heading,
  without numeric geometry or cathode-marker detail. Numeric dimensions appeared
  in a distributor snippet; a usable maker PDF/page image was never fetched.
  Subsequent open/find/screenshot calls failed or reported non-PDF, and the
  coordinator's host fetch returned Request Rejected HTML. These references now
  have empty metadata proposals and explicit DO_NOT_APPLY_MPN gates. Obtain actual
  manufacturer land/polarity drawing before finalizing identifiers; preserve
  current Values/Footprints and the2-5mA visibility hold.
- All inherited fit/current/thermal/BMS/fuse/inrush/copper/process/USB tolerance,
  emergency-contact and firmware commissioning holds remain. This audit is
  not a fabrication BOM, order authorization or energizing/readiness result.

## Evidence and exact checks

Sources: `before-bom.csv`,
`../_konnect_identity_repair_20261014/custom-pad-canonical-current.net`,
`../PCB_A_COMPONENT_CLOSURE.md`, `../PCB_A_PART_SELECTION_REVIEW.md`,
`../PCB_A_INDIA_PARTS_SELECTION.md`, and
`../_direct_converter_integration_20261013/pending-physical-handoff.md`.
Current control/connector contracts and role/skill/context were inspected.
New candidate manufacturer links are recorded in JSON; suggested enrichment
URLs for existing selected parts were not all fetched again.

- `python agent_harness/software/validate_context_memory.py`: FAIL, existing
  changed source snapshots. Current relevant instructions/task sources were
  re-read; no hashes or handoff files were changed.
- `git status --short --untracked-files=all`: read before authored files;
  broad dirty worktree preserved. Later Git ownership check failed under the
  sandbox identity; scoped `git -c safe.directory=D:/Kartik/Projects/AMR status
  --short --untracked-files=all -- PCB/_library_partnumber_cleanup_20261014/partnumber-audit.json
  PCB/_library_partnumber_cleanup_20261014/partnumber-audit.md` passed without
  changing global Git configuration.
- PowerShell `Import-Csv before-bom.csv`, exported-net component/field extraction,
  and `ConvertFrom-Json partnumber-audit.json` audit: PASS, 215 unique references,
  144 without either MPN, 215 exported components/146 nets; zero Value or
  Footprint differences between the report baseline and fresh BOM.
- `Get-FileHash -Algorithm SHA256 -LiteralPath @('PCB/_library_partnumber_cleanup_20261014/before-bom.csv','PCB/_konnect_identity_repair_20261014/custom-pad-canonical-current.net')`:
  completed after correcting an initial invalid positional multi-path invocation.
- Native ERC/DRC/library refresh, all-sheet visual review, simulation, physical
  tests and purchases: NOT RUN by this specialist. Native verification belongs
  to the coordinator's implementation batch.

Follow-on checks: the original BOM/netlist SHA256 still match the recorded
baseline; JSON selection groups and per-reference proposals agree on both
C3/Q12 identifiers. LED evidence clarification removes D6/D9 from eligible
metadata updates and the Lite-On URL from the verified-fetched source list.
No native files or source baseline were changed.

Next handoff: coordinator reviews the closed C3/Q12 identifier proposals and
applies eligible hidden fields through supported native tools,
then exports a fresh BOM and compares graph/identity/geometry/properties and
saved/reopened warning classifications. Independent review follows the final
native result; physical qualification stays separate.
