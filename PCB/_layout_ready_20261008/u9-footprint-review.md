# U9 exact-package footprint review — 2026-10-09

Status: **PROVISIONAL SOURCE CANDIDATE ONLY**. No schematic assignment, library-table change, manufacturing release, purchasing or hardware action. Intended device remains **TPS259480LYWPR**, TI **YWP0012A** PowerWCSP; no package substitution.

## Primary evidence and orientation

Visually reviewed the current [TI TPS25948 datasheet](https://www.ti.com/lit/ds/symlink/tps25948.pdf), SLVSGT9D, revised April 2026: printed p5 Figure 5-1 and p64–66 package/land/stencil drawings, drawing 4228640/A (04/2022). These printed pages are also PDF pages 5 and 64–66. The requested p4 does not contain the pin diagram in this revision.

Downloaded PDF SHA256: `7259B8C694B939B0CDC05821EB4AA8772CA69213635BC2F139AC5D037C648584`.

Figure 5-1 explicitly supplies the **top view**. The numbered contact view on p64 has the opposite vertical ordering: copying it directly would mirror the footprint. Front-board coordinates below use +X right, +Y down; pin 1 is upper left. All positions are relative to package centre, in mm.

| Pad | Function for selected part | X | Y | Copper W × H |
| --- | --- | ---: | ---: | --- |
| 1 | EN/UVLO | -1.060 | -0.675 | 0.20 × 0.25 |
| 2 | OVLO | -1.060 | -0.225 | 0.20 × 0.20 |
| 3 | SPLYGD | -1.060 | +0.225 | 0.20 × 0.20 |
| 4 | FLT | -1.060 | +0.675 | 0.20 × 0.25 |
| 5 | IN | -0.476 | +0.450 | 0.50 × 0.50 |
| 6 | OUT | +0.476 | +0.450 | 0.50 × 0.50 |
| 7 | DVDT | +1.060 | +0.675 | 0.20 × 0.25 |
| 8 | GND | +1.060 | +0.225 | 0.20 × 0.20 |
| 9 | ILM | +1.060 | -0.225 | 0.20 × 0.20 |
| 10 | ITIMER | +1.060 | -0.675 | 0.20 × 0.25 |
| 11 | OUT | +0.476 | -0.450 | 0.50 × 0.50 |
| 12 | IN | -0.476 | -0.450 | 0.50 × 0.50 |

The four power lands are rounded rectangles, not generic circular balls. Eight control lands comprise four corner rectangles and four intermediate squares. Copper bounding dimensions follow p65's exposed-metal pattern. Implemented corner radius is 0.05 mm: this is explicitly dimensioned for the stencil on p66; p65's rounded copper corners do not separately dimension their radius. Independent review must accept that copper-radius implementation choice, rather than treat it as an independently dimensioned copper requirement.

## Implementation choices and unresolved drawing issue

Output: [TI_YWP0012A.kicad_mod](D:/Kartik/Projects/AMR/PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power.pretty/TI_YWP0012A.kicad_mod). Footprint SHA256: `B784BF65CBAB4525C014357A1CF13967A5158C618A03EF0BBC0C02B08881294D`.

NSMD openings use a **chosen +0.025 mm per-side mask expansion**, within p65's 0.05 mm maximum example. This is a provisional process choice, not a frozen supplier capability. Paste uses the same rounded land apertures, explicitly zero size/ratio offsets, following p66's **0.075 mm stencil** example. TI suggests laser-cut trapezoidal aperture walls for release. No extra thermal pad, copper-filled via, or guessed 3D model was added.

P64 is internally inconsistent: the major body outline shows 2.431–2.471 × 1.718–1.758 mm, whereas its inset states D 2.381–2.441 and E 1.668–1.728 mm. Fab graphics conservatively enclose **2.471 × 1.758 mm**, not an asserted nominal size. Maximum height shown is 0.376 mm. The 3.00 × 2.30 mm courtyard is an engineering clearance envelope with at least 0.25 mm around that conservative body. Fab chamfer and external silk dot identify pad 1. **Resolve the conflicting body dimensions against TI's authoritative package master before release.** Pad centres/land sizes are separately clear and are not inferred from either body dimension set.

## Source-only checks

- PASS: loaded with installed KiCad 9 `pcbnew.FootprintLoad`; exactly 12 unique pad numbers; all centres, sizes and 0.05 mm corner radii asserted; all on F.Cu/F.Paste/F.Mask; no model.
- PASS: read current `AMR_Power.kicad_sym` TPS259480LYWPR pin definitions; all 12 function-to-number assignments agree with the table and TI top view. No symbol edit was needed.
- PASS: +0.025 mm mask and zero paste offsets retained even when a temporary in-memory board had +0.05 mm mask, -0.01 mm paste and -10% paste defaults.
- PASS: conservative bounding-rectangle copper gap ≥0.225 mm; corresponding mask web ≥0.175 mm. Actual rounded-corner gaps are no smaller. Saved-source geometry preview checked against TI top view; marker, four power lands and eight controls agree. Preview was an analytical render, not a native PCB/CAM inspection.
- NOT VERIFIED: independent footprint review; native footprint-editor visual/CAM export; placed-board DRC/routing/thermal review; fabrication and assembly acceptance. No native schematic/project file was edited by this task. ERC/netlist are unchanged by a standalone, unassigned footprint and were not re-exported here.

Checks used installed `C:\Program Files\KiCad\9.0\bin\python.exe` with `pcbnew` read-only footprint loading and assertions; temporary PDF/geometry render used PyMuPDF/Pillow. Two initial inspection attempts used incorrect margin API names and failed; the final checks use `GetSolderMaskExpansion(F_Mask)` and `GetSolderPasteMargin(F_Paste)` and passed. No robot runtime or hardware tests ran.

## Specific gates before assignment/release

1. Independent reviewer verifies the above numbering against TI top view, current U9 symbol, and p65/p66 geometry; accepts the 0.05 mm copper-radius choice and resolves the p64 body contradiction. Primary owner decides schematic assignment/library registration only afterward.
2. PCB Power explicitly accepts 0.20 mm control lands, 0.225 mm conservative copper clearance, nominal 0.175 mm mask webs, and the +0.025 mm NSMD opening with registration/tolerance that does not exceed TI's illustrated maximum. Their quoted capability must match the selected process, finish and stackup, not a general marketing minimum.
3. Assembler explicitly accepts YWP0012A handling, orientation and inspection, the 75 µm stencil example and 0.20 mm control apertures. Confirm paste alloy/particle size, aperture release, stencil thickness (or step stencil for mixed packages), placement accuracy, reflow profile and underside-joint inspection/rework. Do not compensate by enlarging pads silently.
4. On the placed board, connect **both IN pads 5/12 and both OUT pads 6/11** with adequate copper; review power paths, voltage drop and dissipation using actual load/inrush limits and stackup. Route control escapes without violating qualified clearances. Do not use unqualified via-in-pad. Verify finished Gerber mask/paste apertures and DRC after placement; this unassigned footprint cannot establish board or thermal readiness.

Until those gates close, keep U9 unassigned and this footprint marked provisional. If PCB Power cannot accept this exact package process, escalate the selected-device/package decision; do not replace it with a generic 12-ball footprint.

## Primary independent check — 2026-10-09

Primary inspected all four retained manufacturer images (printed p5/p64/p65/p66)
and the native footprint text. Top-view numbering and all twelve copper centres/
bounding sizes agree. Independently loaded the saved footprint with KiCad 9
pcbnew and asserted all twelve unique pad numbers/centres/sizes: PASS. The
0.05 mm corner-radius implementation follows the explicit stencil example;
this is accepted as a provisional source choice only, not a proven assembly
process. Body-size inconsistency remains visible in the original drawing and
requires authoritative resolution before release. Native CAM/placed-board DRC
and fabricator/assembler capability remain NOT VERIFIED. No assignment or
registration was made.
