# U9 original provisional visualization

User approved simplified drawing-derived models2026-10-20. Original generator
and WRL, not redistributed supplier3D geometry. Exact selected part
TPS259480LYWPR/YWP0012A. Source TI4228640/A04/2022 page1:
https://www.ti.com/lit/ml/mxcc020/mxcc020.pdf
Original PDF retained with notices; page1 rendered and inspected.

Max body2.471x1.758mm; seating-plane height0.376mm. Terminal protrusion uses
midpoint0.085 of drawing0.07..0.10mm; remaining bodyheight0.291. Rectangular
terminal visualizations use nominal0.20/0.25/0.50mm widths and12documented
centres. Rounded/reflowed solder profiles, exact die-body height/tolerances and
surface artwork omitted. Tiny pin1visual mark is original orientation aid,
not manufacturer's artwork. Overall top0.3762includes0.0002mark.

MCP get_footprint_info for current project TI_YWP0012A gives12pads and source
4228640/A. Drawing bottom view is translated into existing top-view pad
coordinates; WRL uses X=KiCadlocalX,Y=-KiCadlocalY,Zup. Pin1is(-1.06,+.675)
in modelXY. Native association offset0/rotation0/scale1. The revised WRL stores
flat absolute IndexedFaceSet vertices divided by2.54, without Transform nodes.
The first nested-transform version displaced terminal translations in native
J8 testing; flattening avoids that importer-dependent behavior for U9 as well.
`node verify-flat.cjs` independently decodes emitted vertices and checks all12
terminal centres and maximum body dimensions. Fail-first rejection of the old
output and regenerated-file PASS were observed. Native top/index orientation
and side seating were observed, then the association was saved and reopened on
canonical PCB-A2026-10-21. The PCB occludes individual terminals in underside
preview;12terminal centre fit remains an emitted-mesh check, not native terminal
or manufacturing qualification. Full non-model preservation passed.

This is a clearly amber PROVISIONAL envelope/body visualization for private
application development with the selected TI device. No electrical pin-map,
manufacturing, tolerance or solder-process acceptance. Original dimensional
geometry is generated; no restricted/reference STEP was used. Execute
`node generate.cjs` for geometric assertions and output. Native load/scale/fit,
saved association and unchanged-board checks are separate coordinator gates.
