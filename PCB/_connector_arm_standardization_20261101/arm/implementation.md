# Arm fuse order update — 2026-11-01

Authorized by Kartik's request to standardize F5/K5 with F3/K3. Assigned writer
changed only `04_arm_safety.kicad_sch` through Konnect. Parent owns connectors,
PCB transfer and shared documentation. Verified parent backup predates this edit.

Implemented current path:

`MOD1.3 -> F5.1/2 -> K5.3/4 -> RSH2.1/4 -> ARM_PWR_OUT_POS`

F5 moved to schematic (39.37,36.83), ahead of the existing K5 contact.
Its reference/value remain horizontal with separate positions above the symbol.
K5 contact/coil, RSH2 and all other components stayed in place. New local label
`ARM_7V5_FUSED_POS` names F5.2/K5.3. Obsolete `ARM_SHUNT_OUT_POS` was removed;
RSH2.4 now directly shares `ARM_PWR_OUT_POS` with output connector, bleeder,
indicator and voltage sense consumers. Two explanatory notes were replaced to
describe the new order. Emergency, coil/inhibit, reset, Kelvin and UI behavior
notes are unchanged.

Verification:

- Fresh root netlist `after.net`: 223 components,149 nets.
- `verify_arm.py`: PASS. Exactly four pin assignments intentionally changed;
  all other 613 pin/net assignments retained. Component identities, values,
  library sources, source UUIDs and sheet paths retained. Connector field and
  footprint changes J3/J4 are separately owned by parent.
- Root ERC `after-erc.json`: 0 errors,0 warnings, same as parent baseline.
- Drive sheet03 byte-identical to backup.
- Fresh native `after.png` full page and `after-top-detail.png` close view
  inspected. Changed circuit/notes have no clipping or new overlaps. F5 text
  rotation corrected after first render; final image is readable.

The netlist and ERC preceded final reference/value position-only swap. That
last edit changes no field content, wires or pins; final rendering reflects it.
No PCB edits by this agent. New fused segment needs the same arm-current sizing
class during board transfer. Converter/fuse coordination and physical thermal/
safety qualification remain pending; this is no manufacturing release.
