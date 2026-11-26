# D6 / D9 LED selection — 2026-10-31

Selected: Lite-On LTST-C170KGKT, green0805, for the existing local PCB-A
drive/arm power-present indicators. These LEDs are not UI motion permission
or certified relay-contact status. Legacy value strings retain ENABLED_LED
wording; the circuit notes already explain power presence.

## Manufacturer evidence and footprint decision

Lite-On DS22-2000-073, effective2023-01-10, revisionI, was downloaded as a
manufacturer-authored PDF from its distributor mirror because the official
server fetch timed out. Local file LTST-C170KGKT.pdf,434025bytes. Sources:

- Official: https://optoelectronics.liteon.com/upload/download/DS22-2000-073/LTST-C170KGKT.PDF
- Retrieved mirror: https://www.ic-components.de/files/ab/LTST-C170KGKT.pdf

Visually inspected PDF physical pages2,6,7 (printed1/11,5/11,6/11):

- Body2.00x1.25mm, height1.40mm; solder terminals0.50mm long.
- Package drawing identifies the cathode. Assemble that terminal on KiCad pad1;
  Device:LED pin1=K, pin2=A. The manufacturer does not supply numeric terminal
  designations in this drawing; this is our explicit symbol/assembly mapping.
- Datasheet suggested pads1.20x1.20mm, centres2.10mm apart, overall3.30mm,
  inner gap0.90mm.
- Existing stock LED_SMD:LED_0805_2012Metric:0.975x1.40mm roundrect pads,
  centres1.875mm apart, overall2.85mm, inner gap0.90mm. Pad1 atx=-0.9375mm,
  pad2 atx=+0.9375mm. Silkscreen/fab polarity marker is at the pad1 end.

The generic IPC nominal footprint is retained for prototype placement: nominal
terminal contact overlaps are appropriate, and the inner gap matches the maker
recommendation. This is not an assertion that the two land patterns are equal:
the generic footprint has0.225mm less outer toe extension per end and0.20mm more
crosswise pad width. Final paste/reflow/process qualification remains open.
The footprint has a stock3D association; its generic visual body height is not
accepted here as an exact manufacturer mechanical model.

## Electrical screen

Fresh local MCP pin queries and root exported netlist confirm:

- DRIVE_SW_POS -> R10=3.3kohm -> D6 anode; D6 cathode -> battery negative.
- ARM_PWR_OUT_POS -> R16=1.5kohm -> D9 anode; D9 cathode -> battery negative.

At assumed Vf2.0V: drive3.82mA at14.6V; arm3.67mA at7.5V.
The datasheet1.9–2.4V range is specified at20mA, so1.9V is not used as a
guaranteed minimum at these lower currents. Conservative Vf=0 andR=-1% bounds
are4.47mA/65.25mW resistor dissipation for drive and5.05mA/37.88mW for arm.
These are below the selected ordinary0805 resistor0.125W nominal rating at
the40C ambient planning point; local hot-board derating remains a layout check.
Lite-On specifies30mA maximum at25C with temperature derating, and the plotted
40C current limit is well above these currents. Actual brightness at3–4mA and
the eventual enclosed board temperature remain prototype checks.
No reverse-biased operation is intended; bus-negative transients remain a
system-level suppression/qualification task, not closed by this LED selection.

## Saved changes and verification

Editors remained closed with no locks.65-file hash-verified backup precedes
the changes. Konnect set MPN and Manufacturer Part Number=LTST-C170KGKT,
Manufacturer=Lite-On and the official Datasheet URL on D6 and D9. Custom
procurement properties are hidden. Values, footprints, wiring and resistors
were retained.

Fresh root exports:223components,149nets, exact before/after names and pin
memberships preserved; values, footprint IDs, symbol IDs, stamps and hierarchy
paths unchanged. Both BOM MPN pairs verified. Only03_drive_safety.kicad_sch
and04_arm_safety.kicad_sch changed among65project files. ERC0errors/0warnings.
verify_selection.py passed; verification.json contains calculated bounds.

Visual: drive PNG inspected. Konnect arm PNG rasterizer omits R16/D9 graphics
even in the backup; before/after PNG files are byte-identical. A targeted
read-only native diff confirms only the allowed hidden procurement properties
and Datasheet changed. Native KiCad PDF export renders both symbols correctly;
arm-native.pdf and arm-native-led.png were inspected. No native render repair
or tool changes were made. This is a rasterizer observation, not a missing
schematic component.

No PCB synchronization, routing, DRC, purchasing or hardware test was performed.
Next: reviewed schematic-to-PCB synchronization, preserving holes/outline,
stackup, retained placements and custom models; then resume component placement.
