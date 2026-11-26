# PCB-A manual routing checkpoint — 3 November 2026

Kartik is routing manually with step-by-step assistance. This checkpoint records
his local indicator/control wiring; the assistant made no native design edits.

- Live routing readback matched all 73 saved track records exactly: F.Cu,
  0.25 mm width. Seven saved through vias are PACK_NEG, diameter 0.60 mm,
  hole 0.30 mm.
- Source board SHA256:
  `be95654120525fcaa0b46a64aecda0734cc8ef013296d7365abb54763e7cc392`.
- Konnect `run_drc` completed against that saved board with CLI analysis-only
  zone refill (`sync_live_board=false`). The board hash remained unchanged.
  See [DRC report](led-local-drc.json).
- DRC has zero non-connectivity errors, 148 design-rule warnings and four
  optional/DNP schematic-parity warnings. Unconnected items fell from 455 to
  427. No unconnected records mention Q7_BASE, Q8_BASE, Q9_BASE, Q10_BASE,
  ESTOP_LED_BASE, CLEAR_INVALID_BASE or OPTO_DRIVER_GATE.
- All 148 design-rule finding identities (rule, severity, description and item
  UUIDs) match the previous checkpoint. Seven full records differ because
  existing footprint-mismatch warnings follow manually repositioned components.
  No unconnected PACK_NEG records identify these driver transistors or their
  checked pull-down resistors.
- This covers local driver base/gate and return wiring. Long source/supply
  and connector routes remain. Q12 is the optocoupler-driver MOSFET; it is
  distinct from the six LED-driver BJTs Q7-Q11 and Q13.

Next guided task: U4 AP2112 3.3 V regulator. Live readback confirms pins1 VIN
and3 EN are LOGIC_5V, pin2 is PACK_NEG, pin5 is LOGIC_3V3, pin4 is NC.
Begin with the local EN3-to-VIN1 connection using a 0.25 mm track routed outside
the three-pad row, clear of ground pin2. The later supply feed enters VIN1.
Then review C16/C17 placement and route the local regulator/capacitor returns.
U3 and the USB switching-converter loops require their own placement and width
review before routing. Main power and via-array sizing remain provisional.
