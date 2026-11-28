# PCB-A preliminary placement constraints

Date: 2026-10-09. This is a placement brief, not a dimensional PCB layout.
Physical placement remains gated by the selected parts and mechanical envelope
in [layout issue register](PCB_A_LAYOUT_ISSUE_REGISTER.md).

## Functional zones and adjacency

| Zone | Keep together | Keep clear / verify |
| --- | --- | --- |
| Battery entry / main path | J1, F1 holder, K1 power terminals, RSH1 power lands and TVS return path | Short qualified high-current path; actual fault current, fuse clearing, reverse fault and chassis/return policy. Connector/fuse extraction access. No guessed trace widths. |
| Relay controls | Actual relay coil pads, Q1/Q2/Q4 and their selected clamps/bypasses | Coil energy/clamp path short, away from ADC/Kelvin routing. Panel contact loops carry coil current as specified; switching force supported mechanically on PCB-C. |
| Drive / arm branches | F3/K3/J2; MOD1/K5/RSH2/F5/J3 | Load-specific ratings, terminal orientation and copper cooling. Arm converter output is not a generic logic supply. Avoid forcing motor return through signal-reference contacts. |
| Logic regulator | C12/C13, U3, D10, L4, C14/C15, then U4 bypasses | Compact switching-current loop, feedback from output rather than switch node, allowed capacitor ESR and thermal copper. Keep switch node away from monitors and panel-data link. |
| Protected logic / panel | U5/U6, local capacitors, limit resistors, J10/J8 power contacts | Protected supply and dedicated load returns; accessible short/fault test points. Latch-off recovery and powered-off interface behavior must be defined. |
| Compute branch | F6, selected MOD2, RSH3/J4 | Carrier voltage and converter cooling/height must be confirmed. No fixed 5 V Orin assumption; preserve reserved isolated button pair until exact interface is qualified. |
| USB branch | F8, selected MOD3, C30/U9/C31, RSH4/J6 | Short input/output high-current lands using TI guidance. Keep ILM, UVLO/OVLO and DVDT components local; check transient clamps and hub upstream VBUS backfeed. YWP assembly capability gate. |
| Measurement / interfaces | INA226s adjacent to their own shunt Kelvin lands; dividers/filters near intended receiver routing | Kelvin traces separate from load copper, reference returns controlled, I2C/powered-off backfeed resolved. Keep PCB-A and PCB-B 3.3 V domains distinct. |

The root-sheet layout is a connectivity overview, not a physical placement map.
Do not infer board location from sheet position or a qualified net-name prefix.

## Required physical inputs before a floorplan can be frozen

Battery continuation, 2026-10-09: use proposed40 C exterior /60 C local PCB air
for preliminary thermal screens; neither is measured. Converter losses alone
screen17-21 W at budget cases, plus approximately3.7 W reference relay-coil
loss and other electronics/contact losses. Add Orin/hub consumption if in the
same enclosure. No fan size is inferred from these figures alone. Provide a
cooler battery zone away from hot converter exhaust; the label's printed60 C
does not qualify battery charging or safe operation in60 C air. Reserve cooling
and access now, then verify airflow, fan power, dust constraints and fan-failure
behavior before freeze. See [battery review](PCB_A_BATTERY_POWER_PATH_REVIEW.md).

- Maximum usable board envelope, mounting points, enclosure clearance and
  connector insertion/removal directions; actual retained module dimensions
  and heatsink/airflow clearance.
- Actual relay/fuse/connector terminal patterns and heights, fixing/strain relief,
  fuse replacement access and panel mating/actuation loads.
- Fabricator layer stackup, copper weight, min feature/clearance and assembly
  acceptance for the selected packages. Four layers remains a proposal.
- Current and temperature envelopes for each power branch, allowable voltage
  loss and whether terminals/busbars are needed rather than board copper alone.
- Grounding/chassis/EMC intent and both-end PCB-B/C harness definitions.

After these inputs: assign independently verified footprints, transfer the
schematic to PCB, place connectors/large components first, review mechanical
fit and high-current flow, then place regulators/monitors and route. DRC and
supervised bench qualification remain later, distinct gates.
