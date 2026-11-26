# Independent changed-source review and primary disposition

2026-10-13. Reviewer `startup_review`, read-only; no edits or subdelegation.
Scope: startup detail page1 and current converter C8 hidden metadata selection.
Main seven sheets/whole frozen RevB, copper and physical qualification excluded.

Reviewed native hashes:
- Startup schbb800135a67613b775d9244954d4669547070e39c68187da6680919381a214fb.
- Converter sch497ff5df2f7d84ffb007317a6e938c0609674acf5f916307ce071fc180af798b.
- Lead report5983fa3d0c22ad483561d3d885f1d15e68062009d39e7974c1dbea480f24556c.

## Findings and fix pass

1. Reviewer Low: README extended held-zero0.145557V to very-low supply. At
   REF0.2V include the pull-up source term; conditional maximum0.264476V.
   Primary corrected wording and added this independently specified corner
   to the read-only checker. Unknown supervisor injection remains excluded/HOLD.
2. Reviewer Low: buffer service/OV sink upper17.1204µA omitted allocated
   positive0.35µA released-supervisor leakage. Primary tested the corrected
   17.4704µA requirement: RED on old equation, GREEN after adding the term.
   Still below20µA maker row; exact-rail supervisor leakage remains HOLD.

Both are evidence-accuracy corrections within the current work scope, not native
wiring changes or new physical guarantees. Lead report remains frozen historical
analysis; current README/checker/check JSON explicitly supersede these two
statements. No second review or new native edit was needed for numerical/prose
corrections. Fresh source checks and unchanged native hashes verify the fix pass.

## Review gates and observations

Electrical/source translation PASS for the reviewed wiring/identity snapshot:
reviewer independently reconstructed the four named net memberships from native
geometry and matched XML; confirmed IC maker functions and nominal top-view pad
positions, isolated U5NC, six physical parts and excluded X1/U9 endpoints. No
parallel100Ω push-pull path or other consequential wiring defect found.
Conditional HIGH1.353729..1.618290V and partial low-rail screens reproduced.
C8 changes only three hidden fields; visible values/graph/footprints/UUIDs and
converter board preserved.

Visual PASS: startup full page/circuit close, maker pin drawings, converter
overview/left/right close and cap maker page. No collision, clipping or ambiguous
join located. This is bounded changed-page review, not a whole-project pass.

Reviewer ran both Python checkers with `-B` —PASS; current converter ERC0,
geometry/parity0 and50unconnected. Context validator FAIL22stale entries;
no snapshot or host configuration modified. Independent stdout-only native and
corner checks PASS; one Windows printing-encoding failure retriedUTF-8 successfully.
Ordinary Git ownership mismatch handled only by command-local safe.directory.

Qualification stays HOLD: intermediate-A output injection, exact2.5V supervisor
leakage, below0.7/open/backpowered REF, stored EN/fast collapse/ref settling,
RevB comparator accuracy/Schmitt/ICC and dynamic OV energy. The README/report/
sheet display these limitations. No main integration, order, simulation, firmware,
runtime, hardware action or manufacturing release. Next owner: primary closes
technical qualification evidence, then controlled integration/placement/routing.
