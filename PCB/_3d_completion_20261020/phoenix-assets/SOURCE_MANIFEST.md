# Phoenix 1720796 model provenance and alignment

Model: `Phoenix_1720796.stp`, 4,760,313 bytes.
SHA256: `E7267B1D01332F12EA12CA6EA2971533DA046811FC5AA1073D4F2DFCC85564C3`.

Retrieved unchanged from the normal public download linked by the exact
[RSP Supply 1720796 listing](https://rspsupply.com/p-835575-phoenix-contact-1720796-pcb-header-pc-5-2-gf-762.aspx):
[STEP download](https://rspsupply.com/images/downloads/Phoenix/1/Phoenix%201720796/simplified%203d%20model%20of%20the%20item.stp).
The manufacturer identity is [Phoenix Contact PC 5/2-GF-7,62 / 1720796](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796).
No login, account or challenge bypass was used. The public-download socket
restriction was resolved through the approved escalated download mechanism.

STEP header names PHOENIX CONTACT Deutschland GmbH, CADClick and Spatial
InterOp 3D, dated 2022-04-21. AP214, millimetre geometry. No unrestricted
redistribution license is asserted; preserve original bytes/header and source.

Read-only STEP vertex inspection (all six component placements are identity):
body/terminal bounds X=-8.05..23.29, Y=0..29.25, Z=-4.2..14.29 mm.
Terminal-tip centres X=3.81/11.43, Y=19.72/22.26/27.34 mm.
These are nominal model coordinates, not supplier tolerances or kernel validation.

Native KiCad Footprint Properties preview qualified the visualization transform:
scale XYZ=1; rotation XYZ=0; offset XYZ=(-3.81,-27.34,0) mm.
This maps all six legs onto the saved footprint's two columns X=0/7.62 and
rows Y=0/5.08/7.62 mm; bottom previews also show aligned flange holes.
Side preview shows seating at the board surface and solder tails below.
The retained 2012 footprint body envelope differs from the 2022 model by
approximately 0.08 mm in Y; the existing current-revision/sample-fit HOLD remains.
Model visualization is not a manufacturing pin-map or tolerance acceptance.

Targets: J2, F1 and MOD1's two interface headers. MOD1 header offsets are
(-3.81,-27.34,0) and (30.19,-27.34,0) mm, retaining the 34 mm spacing.
F1 models the PCB header ONLY, not the off-board fuse/holder.
MOD1 models the two PCB headers ONLY, not the separate regulator assembly,
cable mates, support or heatsink. No electrical/geometry changes are authorized.

All associations are native edits on the isolated working board. Canonical
promotion status and saved-file verification are recorded separately in
`docs/agentic/work/pcb-a-3d-completion-20261020.md`.
