# Hardware identity audit and development defaults

Date: 2026-10-10. Role: embedded hardware engineer, delegated by primary coordinator.
Mode: local source inspection and proposals; sole authorized write is this report.
No schematic, shared document, firmware, CAD, runtime, purchase or hardware action.

## Result

The repository supports finishing a modular PCB-A design now. Exact installed
Orin carrier, external hub, wrist camera, graphical display and MOD1 board revision
are not established by the available records. Contain those uncertainties in
supported modules and replaceable adapters instead of treating every missing
identity as a reason to stop schematic development. Electrical connection to the
actual loads and final mechanical footprint/fabrication release remain separate gates.

## Installed evidence versus design evidence

| Item | Confirmed local evidence | Inference or unresolved identity | Practical development decision |
| --- | --- | --- | --- |
| MOD1 arm converter | Requirements retain REES52 XL4016E1, supplier item RS1884; buck-only, 7.5 V arm supply. Sources: `PCB/AMR_PCB_DEVELOPMENT_REQUIREMENTS.md:93-106,310-317`; `docs/hardware/Component_specifications.md:361-369`. | Installed exact board revision, terminal geometry and mounting/cooling unverified. XH-M401 CAD model is downloaded geometry, not installed-module proof. | Retain the module on a mechanically supported PCB-A carrier. Use VIN+/VIN-/VOUT+/VOUT- functional terminal landings or a small replaceable adapter; keep terminal-to-pin mapping distinct from a module footprint. Short supported local interconnect is compatible with the carrier approach; do not return to a loose chassis converter. Reserve heatsink/adjustment access and airflow. Preserve below-5-A provisional sustained ceiling, not an 8-A guarantee. |
| Orin module/platform | Device profile records Orin NX 16GB-class, eight CPU cores, Linux model string and NVMe WD Blue SN5100 500GB: `docs/architecture/jetson_orin_nx_device_profile.md:11-44,121-155`. | No carrier PCB part/revision, power-adapter label, barrel dimensions/polarity or exact power-button-header map found. OS string is not carrier identity. | Keep an adjustable buck-boost; screen 75 W continuous/90 W reserve and 19 V development output while retaining a possible 12 V final setting. Existing TDK i1C candidate can address both nominal setpoints. Do not claim either voltage is installed/approved. Use a replaceable output cable adapter and insulated positive/return connector on PCB-A; leave the actual carrier disconnected until its input is identified. |
| External USB hub | Historical Orin USB3 SuperSpeed path and Realtek USB3/USB2 hub enumeration: `docs/architecture/jetson_orin_nx_device_profile.md:412-420,424-430,453-464`. | Those names can be internal hub halves or one hub's USB2/3 functions. No independent external model, power input/adapter or backfeed specification found. Current inventory explicitly says TBD: `docs/hardware/Component_specifications.md:371-378`. | Adopt a new-design compatible self-powered USB3 hub interface: 5 V from MOD3/U9 through J6, data to Orin, no PCB-A USB data routing. Choose hub by required ports, actual per-port and total draw, and upstream-VBUS blocking. Four present devices consume four ports; future USB audio needs a fifth, so reserve a 7-port-class external hub if audio is kept on it. Port count is a design requirement, not a claimed installed model. Keep hub power cable/adapter replaceable. |
| Wrist camera | Active YAML requests generic UVC `/dev/video0`, 640x480 MJPEG at 30 fps; `ros_ws/src/amr_description/config/so101_wrist_webcam.yaml:1-12`. Working preview checkpoint: `docs/project/AMR_project.md:37-38,546`. | No VID/PID, serial or installed model. Logitech C310 CAD package also contains c270c assets; upstream Vinmooog/32x32 UVC examples are alternatives, not installed inventory. | Treat as USB UVC peripheral; retain 5 V/0.5 A allowance and replaceable USB cable. Camera model does not affect PCB-A data pinout because USB data terminates at hub/Orin. Identify actual draw before releasing hub/port budget; this is not a blocker to PCB-A functional design. |
| Graphical display | PCB-C plan specifies replaceable display, STM owner, one connection through PCB-A, no extra panel MCU assumed: `PCB/PCB_C_OPERATOR_PANEL_PLAN.md:20-25,127-150`. No exact graphical model found. | Legacy DSN-DVM/DUM-368 meter and LED-display CAD are not the planned touch/operator HMI and cannot implement its command/status interface. | Choose a low-power smart serial HMI with integral display controller, 5 V supply and bidirectional UART protocol, using an RS485 adapter at the panel to suit reserved A/B/reference path. This is a proposal; affected STM/UI owners must reconcile UART allocation/protocol. Target display plus interface within 465 mA after the 35 mA lamp reservation; otherwise increase/reassign the protected panel budget explicitly. Keep a replaceable display adapter; never assign TTL UART directly to differential A/B labels. |
| Battery pack | Personally inspected preserved supplied photo: `PCB/_battery_review_20261009/installed-pack-label.jpg`; Pro-Range, 18000 mAh, 4Cell 12.8V 3C, -20 to 60 C. User-confirmed XT60 in `docs/hardware/Component_specifications.md:207-223`; review `PCB/PCB_A_BATTERY_POWER_PATH_REVIEW.md:33-58`. | IFR32650 4S3P is a probable supplier-family match, not photo-confirmed exact SKU/cell model. 54 A from 3C arithmetic is not installed BMS/harness capability. | Retain 4S/12.8 V design basis, provisional 14.7 V normal CV-upper screen, F1 30 A candidate, independent external shunt and protected converters. Use 10/11 V only as calculation corners; choose operating UVLO later from loaded minimum and shutdown requirements. No increase to F1. |
| Internal BMS/auxiliary connector | Historical protected pack/internal BMS record; unused connector believed five wires. `docs/hardware/Component_specifications.md:227-236`; `PCB/PCB_A_INDIA_PARTS_SELECTION.md:224-247`. | No BMS part, current/temperature/trip limits, port topology or five-wire function. Five wires are consistent with cumulative 4S taps but do not prove them. | Defer auxiliary connection entirely; reserve future protected multicell or documented BMS communication daughtercard. No raw taps to STM/INA226 or J8/J9/J10. Pack voltage/current monitoring can advance independently. |

## CAD and source search evidence

- `CAD/4 Boughtouts/xh-m401-buck-converter/XH-M401 Buck converter (XL4016E1).step:11-18`
  records `C:/Users/Alejandro/Downloads/...` and timestamp `2021-11-06T19:40:37+01:00`.
  Its companion `Rendering.png`, inspected visually, shows two two-pole screw
  terminals, a shaft potentiometer, toroidal inductor, heatsink and mounting holes.
  These are useful keepout/adapter clues, not a dimensioned installed-board drawing.
- `CAD/5 3D_print/orin enclosure/Nvidia Jetson Orin Nano Super Dev Kit/` contains
  enclosure parts/assembly, not an Orin carrier PCB model or power-input drawing.
- `CAD/4 Boughtouts/logitech-c310-hd-webcam-2.snapshot.6/` contains C310 assets
  and `Logitech c270c` parts. Presence does not resolve installed wrist identity.
- `SO101/SO-ARM100/Optional/Wrist_Cam_Mount_Vinmooog_Webcam/README.md:4-11`
  is upstream mounting guidance. Separate 32x32 UVC mount assets are also present.
- `CAD/4 Boughtouts/volt-meter-led-display-1/` contains a generic LED voltmeter
  STEP/IPT and example images; no graphical-HMI selection evidence.
- Read current inventory, pin map, power budget, connector plan, control architecture,
  PCB-C plan, India parts register, build log, runtime profile, tracker and wrist YAML.
  Repository text search included docs/PCB/ROS/runtime/scripts/Workspace/upstream SO101;
  filename search included native CAD, exports, PDFs, pictures and spreadsheet/BOM names.
  No local purchased graphical-display/hub/Orin-carrier BOM surfaced. No model-code hits
  for P3768/P3509/P3767, reComputer, RTL5411/RTL8153, RSHTECH/UGREEN/Sabrent,
  Nextion/DWIN/ILI9341/ST7789 in searched source-document formats outside generated PCB
  evidence/build/install/log/.git. A negative text search cannot inspect unknown binary
  metadata or prove a model is absent from installed hardware.

## Specific converter and connector recommendations to the primary writer

1. Advance MOD2 with the previously sourced **TDK I1C2W010A120V-001-R** candidate,
   adjustable 9.6-28 V, rather than committing to a fixed 12/19 V board. Current register
   gives pins 1 VIN+, 2 VIN-, 3 ON/OFF, 4 VOUT-, 5 TRIM, 6 VOUT+
   (`PCB/PCB_A_INDIA_PARTS_SELECTION.md:166,188-198`). Carry its maker trim,
   decoupling and external-fuse requirements into a supported daughtercard now.
   Output must remain `ORIN_CONV_OUT_POS` before RSH3 and `ORIN_PWR_POS` after it.
   Keep always-on with main power and no automatic emergency cutoff.
2. Advance MOD3 with previously sourced **TDK I6A24014A033V-001-R** at 5 V:
   pins 1 VIN+, 2 ON/OFF, 3 VIN-, 4 VOUT-, 6 TRIM, 7 SENSE+, 8 VOUT+
   (`PCB/PCB_A_INDIA_PARTS_SELECTION.md:168,189-223`). Output stays `USB_5V`,
   then U9/RSH4/J6. Use conservative 10 V minimum pending maker detail reconciliation;
   include low-pack dropout explicitly. Module capacity is not an 8 A hub entitlement.
3. Existing J6 Mini-Fit Jr candidate can be the PCB-A standardized 5 V connection,
   with an external replaceable hub adapter. J4 can similarly be standardized on
   a mechanically incompatible two-pole power family from 5 V/7.5 V outputs;
   exact carrier-side barrel/pin adapter must remain unassigned. Sources:
   `PCB/PCB_A_INDIA_PARTS_SELECTION.md:103-113`;
   `PCB/PCB_A_CONNECTOR_PLAN.md:360-385`.
4. Preserve J11 as a floating DNP contact reservation. No installed carrier-header
   pin number, GPIO voltage or graceful shutdown/wake behavior can be assigned from
   the OS string. Its identity hold does not prevent the other supplies progressing.
5. Retain U9 nominal 6 A path pending a selected hub contract; 4.6 A total allowance
   includes 2 A future audio reservation, with 8 A converter target. Choose separate
   protected audio power if an ordinary hub port cannot support it; avoid camera
   resets from audio transients. Sources `PCB/PCB_A_DEVICE_POWER_BUDGET.md:135-200`.

Recommendations above reuse the 2026-10-09 local sourced register, not fresh online
verification or procurement. Manufacturer electrical/thermal graphs, physical pin
coordinates and fuse curves need the primary electrical qualification work before
physical assignment/release. No new exact manufacturer claim was introduced.

## Holds that actually require operational or safety input

- Before connecting/energizing Orin: permitted carrier input window, polarity and
  connector; before wiring J11: actual power-button interface. A 19 V planning
  default must never be treated as permission to apply 19 V to an unidentified carrier.
- Before finished module landing/fabrication: retained MOD1 terminal mapping and
  physical geometry, or a deliberately reviewed adaptable carrier which avoids
  reliance on that geometry; safe support/clearance cannot be proved from a download.
- Before pack/fuse/combined-load release: real BMS/harness limits and electrical
  drive/arm/startup envelope, plus battery and electronics thermal qualification.
- Before populating external hub branch: selected hub permitted input, backfeed,
  per-port/aggregate limits and U9 OVLO/current/inrush settings. Hub model selection
  can be made as design work; it does not require knowing the old hub's marketing name.
- Before operation of new power-return design: firmware/Orin permission behavior,
  stale-state rejection, emergency/status/reset qualification and supervised
  commissioning. Existing source/control intent does not demonstrate implementation.

## Checks and freshness

- `git status --short --untracked-files=all`: PASS inspection; extensive existing
  modified/untracked user/team work observed and preserved.
- `python agent_harness/software/validate_context_memory.py`: FAIL existing stale
  snapshots, including electrical skill, pin map, connector/panel/power/control/build
  sources. Current relevant files were read; no hashes or memories rewritten.
- `rg --files --hidden ...` inventory, targeted `rg -n` model searches, STEP header
  inspection and two `view_image` reads: completed. One initial PowerShell `rg` path
  `PCB/*.md` was rejected by rg; subsequent search used directory roots and globs.
- Native current Sheet06 read shows MOD1 `XL4016E1 PCB CARRIER - PROVISIONAL`
  at lines 6394-6403, MOD2 generic daughtercard at 7658-7667 and MOD3 generic USB
  boundary at 7808-7817. These are implementation boundaries, not installed identity.
- No native changes, ERC rerun, simulation or hardware checks in this identity task.
  Primary owns schematic changes and exact before/after checks; this report does not
  claim the earlier ERC0 source checkpoint was freshly reproduced here.

Next handoff: primary/electrical writer uses adjustable converter and replaceable
adapter decisions to finish component-level source design, then coordinates the
display physical layer with STM/UI consumers. Retain only the connection/physical
qualification gates above; do not restart a photo-request loop for camera/display
names that do not affect PCB-A functional connectivity.

## Branch fuse-holder extension: 2026-10-10

Primary requested a bounded read-only check of Keystone 3568 versus 3568-20,
installed KiCad mounting geometry and Eaton ATM mini-blade family. Proposal:
**use plain black Keystone 3568 as the common F2-F9 draft holder**. The -20
suffix is not an electrical upgrade; it is yellow color coding for a 20 A fuse.
Using it for all 1-15 A branches would introduce a misleading service cue.

### Fresh manufacturer evidence

- [Keystone current product 306](https://www.keyelco.com/product.cfm/product_id/306)
  identifies standard 3568 as vertical-entry, through-hole mini automotive,
  30 A, accepting Bussmann ATM/APM and Littelfuse 297/997; UL recognition
  E354010. [Manufacturer drawing](https://www.keyelco.com/product-pdf.cfm?p=306)
  is the drawing linked by the installed KiCad footprint.
- [Keystone M70 pages46-49](https://beta.keyelco.com/userAssets/file/M70p46-49.pdf),
  printed page48, states all 3568 colors are UL rated 30 A at 500 VAC and lists
  3568 black, -10 red, -15 blue, -20 yellow. Its common mini-holder geometry
  gives 9.9 mm x3.40 mm four-hole pitch with diameter1.60 mm; body16.00 x6.73 mm.
  Therefore plain3568 and -20 use the same nominal mounting pattern. Older
  distributor/catalog references with20 A cannot establish a superior -20 rating;
  current maker family/product evidence is the basis for this draft selection.
- [element14 India 2504685](https://in.element14.com/keystone/3568/fuse-holder-0-8-x-2-8mm-pcb-mount/dp/2504685)
  currently identifies exact3568, through-hole, mini blades2.8 x0.8 mm and30 A.
  It exposes an India-facing orderable listing; no purchase/stock reservation done.

### Installed footprint comparison

Read the actual installed file:
`C:/Program Files/KiCad/9.0/share/kicad/footprints/Fuse.pretty/Fuseholder_Blade_Mini_Keystone_3568.kicad_mod`.
Pads1: (0,0),(0,3.40); pads2: (9.92,0),(9.92,3.40), each2.78 mm diameter,
drill1.78 mm (`:218-245`). F.Fab outline16.00 x6.74 mm (`:168-199`).

Nominal pitch/body comparison PASS for draft assignment:9.92 is the .390-inch
conversion, maker catalogue rounds it9.9;3.40 is common. Holes are0.18 mm larger
than maker nominal1.60; there is no lead-interference indicated, but plated
finished-hole tolerance, solder fill, retention and sample fit remain unverified.
Do not call this a tolerance-complete mechanical release. Both solder pins per
potential must attach to the same fuse net; two-pin logical fuse becomes four
physical solder legs, not four separate electrical contacts.

### Eaton mini-fuse draft BOM

[Eaton family catalogue](https://www.eaton.com/content/dam/eaton/products/electrical-circuit-protection/fuses/bussmann-series-catalogs/bus-ele-cat-1007-full-line-catalog-complete.pdf),
section2 page2-12, lists standard non-indicating ATM-1/2/3/5/7-1/2/15 within
the 32 VDC, 1-30 A, 1000 A interrupt family. Maker holder explicitly accepts ATM.
Exact [ATM-7-1/2](https://www.eaton.com/us/en-us/skuPage.ATM-7-1%7B%7D2.html)
and [ATM-15](https://www.eaton.com/us/en-us/skuPage.ATM-15.html) pages corroborate
32 VDC/1 kAIC. Use family drawing for dimensions, not anomalous generic SKU-page
dimension fields. Select standard ATM, not ATM-LP or ATR by name similarity.

| Reference | Present candidate value | Draft standard ATM element |
| --- | ---: | --- |
| F2 | 1 A | ATM-1 |
| F3 | 15 A | ATM-15 |
| F4 | 7.5 A | ATM-7-1/2 |
| F5 | 7.5 A | ATM-7-1/2 |
| F6 | 15 A | ATM-15 |
| F7 | 3 A | ATM-3 |
| F8 | 5 A, DNP branch | ATM-5, retains DNP until whole branch reviewed |
| F9 | 2 A | ATM-2 |

This establishes a compatible holder/element family and useful draft part
numbers. It does not prove warm-enclosure continuous capacity, inrush survival,
fault clearing/interruption at the installed pack, converter-required fuse speed,
wire/PCB/relay coordination or stock of every exact fuse. Keep F1 separate MIDI.
Do not claim500 VAC holder rating grants a DC fuse interruption rating.

Checks: refreshed shared brief/protocol/embedded handoff; context validator still
FAIL pre-existing snapshot differences. Installed footprint full read and targeted
pad checks completed; native present F2-F9 values read, including F5 in
Sheet04 lines2403-2411 at7.5 A. Maker product/catalogue and Eaton family/SKU sources browsed.
Initial wrong element14 slug failed; corrected exact2504685 page opened. Primary
PDF screenshot call returned a reference without usable image in this tooling;
geometry conclusion uses extracted maker catalogue plus actual KiCad source.
No native edits, ERC, current/thermal test, sample-fit test or hardware action.

## Remaining connector package closure - 2026-10-10 source-design pass

Scope: J2/J8/J10 package and pad numbering only. Parent coordinator owns native
schematics, libraries and shared records. This section is a handoff, not an
implemented footprint or fabrication release. Shared brief/protocol/embedded
handoff refreshed; current native Sheet07 examined. J2, J8 and J10 still have
blank Footprint properties (`07_connectors.kicad_sch:3560`, `:3436`, `:3770`).
Current connector-plan allocations remain unchanged (`PCB_A_CONNECTOR_PLAN.md:382`,
`:436`, `:458`); stale historical allocations must not become new cavity maps.

### Package facts established without model questions

| Interface | Retained exact package | Drawing-supported geometry |
| --- | --- | --- |
| J2 drive | Phoenix Contact 1720796 PC5/2-GF-7,62; mate1777833 | TWO electrical potentials, THREE solder legs per potential; pole pitch7.62mm; rectangular leg0.8x1mm; recommended hole1.3mm; solder length5mm. Threaded flange,31.34mm wide,14.29mm deep,19.29mm overall high including legs. |
| J8 panel | Molex90130-1120; mate90142-0020 | 20 fully loaded vertical TH positions,2.54mm row and column pitch;1.00mm recommended hole (+0.10/-0.05),0.65mm square pin,1.6mm recommended PCB,2.90mm tail. Straight-header table A22.86/B27.74/C25.90mm. |
| J10 PCB-B | Molex90130-1140; mate90142-0040 | Same family and pitch,40 fully loaded positions. Straight-header table A48.26/B53.14/C51.30mm. No PCB locating pegs or PCB-retention legs on either exact part. |

Primary sources: [Phoenix1720796 product](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796),
[Phoenix dimensional image](https://caas.phoenixcontact.com/caas/v1/stable/media/53110/full/b1500?format=jpg),
[Molex header drawing SDA-90130 PSD001 CA6](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90130/901301210_sd.pdf),
[Molex mating housing drawing SD-90142 PSD001 P1](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/901/90142/901420010_sd.pdf),
and exact [20-position](https://www.molex.com/en-us/products/part-detail/901301120)
and [40-position](https://www.molex.com/en-us/products/part-detail/901301140) maker pages.

Electrical package guidance: Phoenix nominal32A is NOT qualification of this
drive branch. All three legs of each potential must participate in the current
path; do not multiply32A by3. Molex header maximum3A/contact is not authorization
to parallel arbitrary signal returns or increase J8/J10 power allocations.
Polarized-to-mate and locked does not mean independently keyed by interface;
Molex specifies keying=No and polarized-to-PCB=No. Use exact part-specific body
orientation and visible pin1 markings, not a symmetry assumption.

### Footprint implementation recommendation

Retain these fixed packages; no converter/carrier identity question prevents
their source-design closure. Create project-local exact-part footprints. A stock
Phoenix2-terminal footprint with only two solder pads is NOT usable for J2.
Use six plated pads with repeated electrical pad numbers1,1,1 and2,2,2,
after anchoring their grouping and flange holes to the drawing. Preserve the
two-pin schematic symbol: J2.1 DRIVE_SW_POS; J2.2 PACK_NEG. Do not invent six
independent electrical pins or treat electrically active solder legs as NPTH.

No installed exact90130 or1720796 package was found by filename search in KiCad9.
Stock `Connector_IDC:IDC-Header_2x10_P2.54mm_Vertical` and corresponding2x20
provide useful pad-bank templates ONLY:1mm drill,1.7mm copper pad,odd/even grid.
They are not exact Molex packages. The stock2x10 Fab body width6.5mm differs from
Molex drawing10.90mm; copying its outline, keyway, courtyard or3D model would
silently misrepresent the selected part.

Pending visual transcription: coordinator is retrieving manufacturer drawing
pixels into the authorized work packet. Web extracted text confirms dimensions
and CKT1/CKT2 references, but this specialist has not yet inspected the image
views. Shell/node public-host DNS and browser availability prevented local
image retrieval. Consequently final J2 leg offsets/flange pattern, Molex body
offset and mating-view orientation are not asserted from text alone. This is
a source-access/transcription item for the coordinator, not a request to Kartik
for new hardware identities or a reason to abandon the selected packages.
