# Orin direct-battery input library qualification

Prepared2026-10-31. Scope: NEW supporting library and disposable test project only. No canonical schematic, project, library table or board changed. Kartik retains manual schematic implementation.

## Deliverables

- `AMR_Orin_Input.kicad_sym`: `AMR_Orin_Input:TPS259824LNRGER`.
- `AMR_Orin_Input.pretty/TI_RGE0024M_QFN24_4x4mm_2EP.kicad_mod`.
- `pin-map.csv`: all26 numbered electrical contacts; `asset-readback.json` contains actual Konnect query-back data.
- `asset-checks.json`, `scratch-instance-readback.json`, `asset-hashes.json`.
- Native disposable schematic: `symbol-scratch.png`, readable close-view `symbol-detail.png`.
- Native disposable PCB: `footprint-final-native.pdf`, `.png`, and `footprint-final-copper-detail.png`.

## Sources and physical map

Texas Instruments TPS25982 SLVSEI3D May2026, https://www.ti.com/lit/ds/symlink/tps25982.pdf. Cached source `../_cost_migration_20261030/tps25982-current.pdf`; functional pin descriptions p5-6 and mechanical pages55-57. Package RGE0024M drawing4223975/B March2018, https://www.ti.com/lit/pdf/qfnd572. Relevant manufacturer pages rendered to `ti-page-5/55/56/57.png` and inspected.

PCB top/component view: pin1 upperleft; numbering counterclockwise. Perimeter pitch0.5mm; opposing row centers3.825mm; lands0.575x0.24mm with R0.05 rounded corners. Pad25VIN is2.7x1.45mm centered(0,-0.625), pad26GND is2.7x0.85mm centered(0,+0.925). They are distinct electrical lands, not interchangeable thermal grounds. Gap0.4mm.26 contacts plus4 unnumbered paste-only apertures =30 pad primitives. No holes or thermal vias.

The four EP paste windows follow the maker stencil example: width1.188mm atx+/-0.694mm; pad25 windows1.3mm high at y-0.625, pad26 windows0.76mm high at y+0.925. R0.05 corners. Perimeter paste equals perimeter copper. Explicit filled F.Mask rectangles expand copper bounds0.07mm each side to avoid depending on board-global mask settings; mask corners are square, while copper/paste retain maker rounded corners. Minimum adjacent perimeter mask web0.12mm; board-level mask/paste DFM still required.

## Gates completed

- Konnect library creation and query-back: all26 pin functions, types, numbers and all30 pad primitives checked.
- Independent numerical comparison to manufacturer coordinates/dimensions and26-row pin map: PASS.
- Disposable schematic placement: saved readback and26 pin locations PASS. Native rendered close-view inspected: no text/pin/body overlap.
- Disposable final PCB instance at(60,50), F.Cu, rotation0, UUID `fdae7ee2-5ce7-4cc2-b757-a783dd6cfe26`: independently read-only parsed because MCP reference query was unavailable. All30 complete pad trees and all final graphics/attributes/descriptions/tags match library exactly. Native reference `U2` exists as legacy `fp_text reference`; it was not lost.
- Native KiCad CLI PCB PDF export PASS; two EPs, orientation and marker visually inspected. Whole disposable board contains two test footprints10mm apart and their deliberately long library-value texts overlap; only the physical footprint/component detail is accepted here. No product board is being handed off with that text layout.

## Tool limitations and remaining checks

Konnect `get_component_pads` failed to recognize the disposable saved board's legacy `fp_text reference`, returning notfound. This is not proof of a missing native reference. Exact UUID/reference-bound saved-tree comparison and native export cover the physical readback gap; no live IPC reference-query pass is claimed. KiCad9 Python could not open the newer test-board format; it was not used as acceptance evidence.

The symbol Footprint property is blank because the installed symbol-creation API does not set that field. After adding U14 manually, explicitly assign `AMR_Orin_Input:TI_RGE0024M_QFN24_4x4mm_2EP`. Library tables are registered in the disposable `scratch` project only; register both libraries in the active project through KiCad GUI as described in the manual guide.

Accepted for prototype schematic/layout use with the above explicit assignment. No3D model. No manufacturing release: assembly stencil/mask process, copper-current/thermal design, any added thermal vias, inrush/load/SOA, carrier limits, transients and final board DRC remain required. No hardware was energized or tested.
