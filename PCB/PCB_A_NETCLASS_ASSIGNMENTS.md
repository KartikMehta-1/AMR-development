# PCB-A netclass assignments

2026-10-20. Provisional sizing applied — NOT final power-routing approval.

## Current applied settings (supersedes the grouping snapshot below)

Widths assume 70 um finished outer copper and illustrative 100 mm conductors;
see [calculation and limits](PCB_A_ROUTING_SIZE_SCREEN.md). The existing UNSIZED
suffixes remain deliberately: actual path length, supplier stackup, neck-down,
fault and thermal qualification are still open. No board geometry changed.

| Class | Track width mm |
| --- | ---: |
| CONTROL_SIGNAL / SENSE_ANALOG | 0.25 |
| PWR_MAIN_UNSIZED / RETURN_UNSIZED | 22.25 |
| PWR_DRIVE_UNSIZED | 11.25 |
| PWR_ARM_IN_UNSIZED | 5.75 |
| PWR_ARM_OUT_UNSIZED | 7.50 |
| PWR_ORIN_IN_UNSIZED | 7.25 |
| PWR_ORIN_OUT_UNSIZED | 11.75 |
| PWR_USB_IN_UNSIZED | 3.25 |
| PWR_USB_OUT_UNSIZED (raw USB_5V only) | 12.00 |
| PWR_USB_PROTECTED_PROVISIONAL | 9.00 |
| PWR_LOGIC_IN_UNSIZED | 1.00 |
| PWR_LOGIC_OUT_UNSIZED (LOGIC_5V only) | 3.00 |
| PWR_MON3V3_PROVISIONAL | 0.25 |
| PWR_AUX5V_UNSIZED (PCB-B only) | 2.25 |
| PWR_PANEL5V_PROVISIONAL | 1.50 |
| SAFETY_COIL_UNSIZED | 1.50 |
| SWITCH_LOCAL_UNSIZED / Default (unchanged) | 0.20 |

All classes retain 0.20 mm clearance and 0.60/0.30 mm via/drill. These vias are
NOT qualified power transitions. A first 0.25 mm power clearance trial caused
23 fixed-footprint pad-gap errors; retaining 0.20 mm restored baseline DRC.
Prefer 0.25 mm spacing where practical without changing package lands blindly.

Splits from the original listing below:

- `/LOGIC_3V3` -> PWR_MON3V3_PROVISIONAL.
- `/Connectors{slash}PANEL_5V_PROT` -> PWR_PANEL5V_PROVISIONAL.
- `/Connectors{slash}HUB_5V_PROT` and `/Regulators Logic/HUB_SWITCH_OUT_POS`
  -> PWR_USB_PROTECTED_PROVISIONAL.

Readback found 18 intended nets missing from their classes after the earlier
project had been saved: some patterns had collapsed to literal `slash`.
Restored these with `?slash?` instead of `{slash}` in assignment patterns; each
question mark matches one character. All 117 intended non-NC nets now resolve
to exactly one intended class; 27 NC nets stay Default. There are 20 classes
including Default. Seven pre-existing inert `slash` patterns remain unmatched;
the available MCP has no delete-pattern operation. They match no saved board
net and require later native cleanup. GUI save/reopen durability of the new
brace-free patterns remains to verify; saved readback passes now.

Saved DRC: 624 total, unchanged: 474 unrouted, 146 library findings and four
reserved parity findings. Default and all settings outside net_settings are
unchanged against this task's backup; canonical PCB hash remains
ea0f478842da280cbe42185459d1cc2fe4ca12738ca658a734fa5dbe76a82a62.
Evidence/backup: `PCB/_netclass_sizing_20261020/`.

## Historical grouping snapshot (not current dimensions/membership)

User selected PCB Power fabrication AND component assembly, four copper layers,
and a board-size constraint of no more than 200 x 200 mm for their published
sub-0.50 mm pitch assembly category. Current 240 x 180 mm outline is NOT resized
by this task; board fit, assembly rails and final panel acceptance remain open.
Source: https://www.pcbpower.com/technology/technical-capabilities-pcba

## Settings and limits

All new classes retain existing 0.20 mm track width, 0.20 mm clearance,
0.60 mm via diameter and 0.30 mm via hole. These are staging placeholders,
NOT current-capacity calculations. Do not route power using these values.
Classes named UNSIZED require copper/thermal/drop/via sizing before routing.
CONTROL_SIGNAL and SENSE_ANALOG geometry also remains subject to selected
copper process, fine-pitch pad escape and fabrication/assembly review.

One shared PACK_NEG return is intentional; it is not split into separate grounds.
Netclasses do not enforce short loops, paired Kelvin routes, quiet feedback,
ground continuity, via-array current sharing or adequate copper-zone geometry.
SWITCH_LOCAL_UNSIZED includes LM2596 SW and USB bootstrap nets, which require
individual local routing rather than one common width assumption.

## Exact board assignments

Names below are literal KiCad net names, including `{slash}` text. The plan is
based on 144 distinct saved board nets. 117 non-NC nets get exact assignments;
27 intentional no-connect nets remain Default. PRECHARGE_R_IN and the J7.1 NC
are schematic-only reservations absent from this board, not omitted routed nets.

### CONTROL_SIGNAL (46)

- `/Arm Safety/ARM_GATE`
- `/Arm Safety/ARM_LED_A`
- `/Arm Safety/Q5_GATE`
- `/Arm Safety{slash}ARM_INHIBIT_HI`
- `/Connectors/ARM_LED_DRV`
- `/Connectors/AUX_BUF_OUT`
- `/Connectors/AUX_HEALTHY_NODE`
- `/Connectors/B_LOCAL3V3_RX_BIAS`
- `/Connectors/CLEAR_INVALID_BASE`
- `/Connectors/DRIVE_LED_DRV`
- `/Connectors/ESTOP_AUX_LOOP`
- `/Connectors/ESTOP_LED_BASE`
- `/Connectors/ESTOP_LED_DRV`
- `/Connectors/ESTOP_STATUS_N`
- `/Connectors/FAULT_LED_DRV`
- `/Connectors/FAULT_LED_REQ`
- `/Connectors/INVALID_LED_BASE`
- `/Connectors/MAIN_LED_DRV`
- `/Connectors/OPTO_ANODE`
- `/Connectors/OPTO_CATHODE`
- `/Connectors/OPTO_DRIVER_GATE`
- `/Connectors/ORIN_BTN_PANEL_A`
- `/Connectors/ORIN_BTN_PANEL_B`
- `/Connectors/PANEL_DATA_A`
- `/Connectors/PANEL_DATA_B`
- `/Connectors/Q10_BASE`
- `/Connectors/Q7_BASE`
- `/Connectors/Q8_BASE`
- `/Connectors/Q9_BASE`
- `/Connectors/STM_RESET_CONTACT_A`
- `/Connectors/STM_RESET_CONTACT_B`
- `/Connectors{slash}ARM_MON_ALERT_N`
- `/Connectors{slash}DRIVE_INHIBIT_HI`
- `/Connectors{slash}I2C_SCL`
- `/Connectors{slash}I2C_SDA`
- `/Connectors{slash}PACK_MON_ALERT_N`
- `/Connectors{slash}USB_HUB_FAULT_N`
- `/Connectors{slash}USB_HUB_OFF_REQ`
- `/Drive Safety/DRIVE_LED_A`
- `/Drive Safety/K3_GATE`
- `/Drive Safety/Q3_GATE`
- `/Pack Entry/K1_GATE`
- `Net-(MOD2-ON{slash}OFF_N)`
- `Net-(MOD3-SYNC_MODE)`
- `Net-(Q6-G)`
- `Net-(U9-FLT)`

### PWR_ARM_IN_UNSIZED (1)

- `/Branch Fuses{slash}ARM_CONV_FUSED_POS`

### PWR_ARM_OUT_UNSIZED (4)

- `/Arm Safety/ARM_RELAY_OUT_POS`
- `/Arm Safety/ARM_SHUNT_OUT_POS`
- `/Arm Safety{slash}ARM_7V5_UNSW_POS`
- `/Arm Safety{slash}ARM_PWR_OUT_POS`

### PWR_AUX5V_UNSIZED (2)

- `/Connectors{slash}PANEL_5V_PROT`
- `/Connectors{slash}PCB_B_5V_PROT`

### PWR_DRIVE_UNSIZED (2)

- `/Branch Fuses{slash}DRIVE_FUSED_POS`
- `/Connectors{slash}DRIVE_SW_POS`

### PWR_LOGIC_IN_UNSIZED (1)

- `/Branch Fuses{slash}LOGIC_CONV_FUSED_POS`

### PWR_LOGIC_OUT_UNSIZED (2)

- `/LOGIC_3V3`
- `/Regulators Logic/LOGIC_5V`

### PWR_MAIN_UNSIZED (4)

- `/Pack Entry/MASTER_CONTACT_OUT_POS`
- `/Pack Entry/PACK_FUSED_POS`
- `/Pack Entry/PACK_RAW_POS`
- `/SYS_BUS_POS`

### PWR_ORIN_IN_UNSIZED (1)

- `/Branch Fuses{slash}ORIN_CONV_FUSED_POS`

### PWR_ORIN_OUT_UNSIZED (2)

- `/Connectors{slash}ORIN_PWR_POS`
- `/Regulators Logic{slash}ORIN_CONV_OUT_POS`

### PWR_USB_IN_UNSIZED (1)

- `/Branch Fuses{slash}USB_AUX_FUSED_POS`

### PWR_USB_OUT_UNSIZED (3)

- `/Connectors{slash}HUB_5V_PROT`
- `/Regulators Logic/HUB_SWITCH_OUT_POS`
- `/Regulators Logic{slash}USB_5V`

### RETURN_UNSIZED (1)

- `/Arm Safety{slash}PACK_NEG`

### SAFETY_COIL_UNSIZED (8)

- `/Arm Safety/K5_COIL_LOW`
- `/Arm Safety{slash}ARM_ESTOP_OK_POS`
- `/Connectors{slash}MAIN_SW_CMD_POS`
- `/Connectors{slash}SAFETY_MON_FUSED_POS`
- `/Drive Safety/K3_COIL_LOW`
- `/Drive Safety{slash}DRIVE_ESTOP_OK_POS`
- `/Pack Entry/K1_COIL_LOW`
- `/Pack Entry{slash}MAIN_CTRL_FUSED_POS`

### SENSE_ANALOG (36)

- `/Arm Safety{slash}ARM_SHUNT_KELVIN_N`
- `/Arm Safety{slash}ARM_SHUNT_KELVIN_P`
- `/Connectors/AUX_REF_HI`
- `/Connectors/AUX_REF_LO`
- `/Connectors/ESTOP_AUX_FILTER`
- `/Connectors{slash}LOGIC_5V_SENSE_DIV`
- `/Connectors{slash}MON_3V3_SENSE_DIV`
- `/Connectors{slash}SYS_BUS_SENSE_DIV`
- `/Current Monitoring{slash}ORIN_SHUNT_KELVIN_N`
- `/Current Monitoring{slash}ORIN_SHUNT_KELVIN_P`
- `/Current Monitoring{slash}PACK_SHUNT_KELVIN_N`
- `/Current Monitoring{slash}PACK_SHUNT_KELVIN_P`
- `/Current Monitoring{slash}USB_HUB_SHUNT_KELVIN_N`
- `/Current Monitoring{slash}USB_HUB_SHUNT_KELVIN_P`
- `/Drive Safety{slash}DRIVE_BUS_SENSE_DIV`
- `/Regulators Logic/USB_HUB_EN_UVLO`
- `/USB Converter/FB_LOCAL`
- `Net-(MOD3-RT)`
- `Net-(R91-Pad2)`
- `Net-(U1-Vbus)`
- `Net-(U1-Vin+)`
- `Net-(U1-Vin-)`
- `Net-(U2-Vbus)`
- `Net-(U2-Vin+)`
- `Net-(U2-Vin-)`
- `Net-(U5-ILIM)`
- `Net-(U6-ILIM)`
- `Net-(U7-Vbus)`
- `Net-(U7-Vin+)`
- `Net-(U7-Vin-)`
- `Net-(U8-Vbus)`
- `Net-(U8-Vin+)`
- `Net-(U8-Vin-)`
- `Net-(U9-DVDT)`
- `Net-(U9-ILM)`
- `Net-(U9-OVLO)`

### SWITCH_LOCAL_UNSIZED (3)

- `/Regulators Logic/LM2596_SW`
- `Net-(MOD3-CBOOT)`
- `Net-(MOD3-RBOOT)`

## Remaining Default

- `unconnected-(J10-Pin_20-Pad20)`
- `unconnected-(J10-Pin_21-Pad21)`
- `unconnected-(J10-Pin_22-Pad22)`
- `unconnected-(J10-Pin_29-Pad29)`
- `unconnected-(J10-Pin_33-Pad33)`
- `unconnected-(J10-Pin_34-Pad34)`
- `unconnected-(J10-Pin_35-Pad35)`
- `unconnected-(J10-Pin_36-Pad36)`
- `unconnected-(J10-Pin_37-Pad37)`
- `unconnected-(J10-Pin_40-Pad40)`
- `unconnected-(J8-Pin_14-Pad14)`
- `unconnected-(J8-Pin_19-Pad19)`
- `unconnected-(J8-Pin_20-Pad20)`
- `unconnected-(J9-Pin_5-Pad5)`
- `unconnected-(J9-Pin_8-Pad8)`
- `unconnected-(MOD2-TRIM-Pad5)`
- `unconnected-(MOD3-NC-Pad16)`
- `unconnected-(MOD3-PG-Pad13)`
- `unconnected-(MOD3-SW-Pad4)`
- `unconnected-(U13-NC-Pad1)`
- `unconnected-(U4-NC-Pad4)`
- `unconnected-(U5-FAULT-Pad4)`
- `unconnected-(U6-FAULT-Pad4)`
- `unconnected-(U7-~{Alert}-Pad3)`
- `unconnected-(U8-~{Alert}-Pad3)`
- `unconnected-(U9-ITIMER-Pad10)`
- `unconnected-(U9-SPLYGD-Pad3)`

## Verification

Application/readback and project preservation are recorded in
`docs/agentic/work/pcb-a-netclasses-20261020.md` and task-local evidence under
`PCB/_netclasses_20261020/`. Manufacturing stackup, power-route sizing and board
resize/repacking are separate pending activities. No fabrication readiness.

