# PCB-A current-source component inventory

Generated from the fresh full-root native netlist on 2026-10-09: final.xml.
This is a schematic-symbol inventory, **not an approved purchasing BOM**.
Separate coil/contact representations must be consolidated after selecting the physical relay.

- Exported components: 195
- Without assigned footprints: 179
- Exact pin-to-net data and symbol fields: `component-inventory.json`.
- Board-included symbols: 192; unassigned footprints: 176. Includes DNP/test-point reservations, not a purchasing quantity.

| Sheet | Exported components |
| --- | ---: |
| /Arm Safety/ | 15 |
| /Branch Fuses/ | 6 |
| /Connectors/ | 45 |
| /Current Monitoring/ | 43 |
| /Drive Safety/ | 15 |
| /Pack Entry/ | 19 |
| /Regulators Logic/ | 52 |

| Reference | Sheet | Current value | Current footprint |
| --- | --- | --- | --- |
| C1 | /Pack Entry/ | 100 nF bus-sense filter | (unassigned) |
| C2 | /Pack Entry/ | 100 nF, 50 V control decoupling | (unassigned) |
| C3 | /Pack Entry/ | 10 uF, 35 V control bulk | (unassigned) |
| D1 | /Pack Entry/ | K1 COIL FLYBACK - TBD | (unassigned) |
| D2 | /Pack Entry/ | 18 V BUS TVS - PROVISIONAL | (unassigned) |
| D3 | /Pack Entry/ | 12 V MASTER_GATE_CLAMP - PROVISIONAL | (unassigned) |
| F1 | /Pack Entry/ | 30 A MIDI - PROVISIONAL | (unassigned) |
| F2 | /Pack Entry/ | 1 A MAIN CONTROL - PROVISIONAL | (unassigned) |
| J1 | /Pack Entry/ | BATTERY_IN_XT60 | (unassigned) |
| K1 | /Pack Entry/ | MASTER_POWER_CONTACT_NO - TBD | (unassigned) |
| K2 | /Pack Entry/ | PRECHARGE_CONTACT_NO - DNP/TBD | (unassigned) |
| L1 | /Pack Entry/ | K1 MASTER RELAY COIL REPRESENTATION - TBD | (unassigned) |
| Q1 | /Pack Entry/ | NVRGS055N06CLT1G - PROVISIONAL CANDIDATE | (unassigned) |
| R1 | /Pack Entry/ | 100 Ohm gate resistor | (unassigned) |
| R2 | /Pack Entry/ | 100 kOhm gate pull-down | (unassigned) |
| R3 | /Pack Entry/ | 47 kOhm bus-sense upper resistor | (unassigned) |
| R4 | /Pack Entry/ | 10 kOhm bus-sense lower resistor | (unassigned) |
| RPRE1 | /Pack Entry/ | PRECHARGE_RESISTOR - DNP/TBD | (unassigned) |
| RSH1 | /Pack Entry/ | 0.75 mOhm, 100 A/75 mV - PROVISIONAL | (unassigned) |
| F3 | /Branch Fuses/ | 15 A DRIVE BRANCH - PROVISIONAL | (unassigned) |
| F4 | /Branch Fuses/ | 7.5 A ARM CONVERTER INPUT - PROVISIONAL | (unassigned) |
| F6 | /Branch Fuses/ | 15 A ORIN CONVERTER INPUT - PROVISIONAL | (unassigned) |
| F7 | /Branch Fuses/ | 3 A LOGIC CONVERTER INPUT - PROVISIONAL | (unassigned) |
| F8 | /Branch Fuses/ | 5 A USB/AUX CONVERTER INPUT - DNP/PROVISIONAL | (unassigned) |
| F9 | /Branch Fuses/ | 2 A SAFETY/MONITORING - PROVISIONAL | (unassigned) |
| C4 | /Drive Safety/ | 100n DRIVE_BUS_SENSE_FILTER - PROVISIONAL | (unassigned) |
| D4 | /Drive Safety/ | K3 COIL TVS SUPPRESSION - TBD | (unassigned) |
| D5 | /Drive Safety/ | 12 V DRIVE_GATE_CLAMP - PROVISIONAL | (unassigned) |
| D6 | /Drive Safety/ | GREEN DRIVE_ENABLED_LED - PROVISIONAL | (unassigned) |
| K3 | /Drive Safety/ | DRIVE_POWER_CONTACT_NO - TBD | (unassigned) |
| L2 | /Drive Safety/ | K3 DRIVE RELAY COIL REPRESENTATION - TBD | (unassigned) |
| Q2 | /Drive Safety/ | NVRGS055N06CLT1G - PROVISIONAL CANDIDATE | (unassigned) |
| Q3 | /Drive Safety/ | 2N7002 DRIVE_INHIBIT - PROVISIONAL | (unassigned) |
| R5 | /Drive Safety/ | 4.7k DRIVE_GATE_FEED - PROVISIONAL | (unassigned) |
| R6 | /Drive Safety/ | 100k DRIVE_GATE_PULLDOWN - PROVISIONAL | (unassigned) |
| R7 | /Drive Safety/ | 100k INHIBIT_GATE_PULLDOWN - PROVISIONAL | (unassigned) |
| R8 | /Drive Safety/ | 47k 1% DRIVE_BUS_SENSE_TOP - PROVISIONAL | (unassigned) |
| R9 | /Drive Safety/ | 10k 1% DRIVE_BUS_SENSE_BOTTOM - PROVISIONAL | (unassigned) |
| R10 | /Drive Safety/ | 3.3k DRIVE_LED - PROVISIONAL | (unassigned) |
| R11 | /Drive Safety/ | 1k DRIVE_INHIBIT_GATE - PROVISIONAL | (unassigned) |
| D7 | /Arm Safety/ | K5 COIL TVS SUPPRESSION - TBD | (unassigned) |
| D8 | /Arm Safety/ | 12 V ARM_GATE_CLAMP - PROVISIONAL | (unassigned) |
| D9 | /Arm Safety/ | GREEN ARM_ENABLED_LED - PROVISIONAL | (unassigned) |
| F5 | /Arm Safety/ | 7.5 A ARM OUTPUT - PROVISIONAL | (unassigned) |
| K5 | /Arm Safety/ | ARM_POWER_CONTACT_NO - TBD | (unassigned) |
| L3 | /Arm Safety/ | K5 ARM RELAY COIL REPRESENTATION - TBD | (unassigned) |
| Q4 | /Arm Safety/ | NVRGS055N06CLT1G - PROVISIONAL CANDIDATE | (unassigned) |
| Q5 | /Arm Safety/ | 2N7002 ARM_INHIBIT - PROVISIONAL | (unassigned) |
| R12 | /Arm Safety/ | 4.7 kOhm ARM_GATE_FEED - PROVISIONAL | (unassigned) |
| R13 | /Arm Safety/ | 100 kOhm ARM_GATE_PULLDOWN - PROVISIONAL | (unassigned) |
| R14 | /Arm Safety/ | 100 kOhm ARM_INHIBIT_GATE_PULLDOWN - PROVISIONAL | (unassigned) |
| R15 | /Arm Safety/ | 1 kOhm ARM_INHIBIT_GATE - PROVISIONAL | (unassigned) |
| R16 | /Arm Safety/ | 1.5 kOhm ARM_ENABLED_LED - PROVISIONAL | (unassigned) |
| R17 | /Arm Safety/ | 1 kOhm ARM_BUS_DISCHARGE - PROVISIONAL | (unassigned) |
| RSH2 | /Arm Safety/ | 3.75 mOhm, 20 A/75 mV - PROVISIONAL | (unassigned) |
| C5 | /Current Monitoring/ | 100 nF PACK_KELVIN_DIFF_FILTER - PROVISIONAL | (unassigned) |
| C6 | /Current Monitoring/ | 100 nF ARM_KELVIN_DIFF_FILTER - PROVISIONAL | (unassigned) |
| C7 | /Current Monitoring/ | 100 nF PACK_VBUS_FILTER - PROVISIONAL | (unassigned) |
| C8 | /Current Monitoring/ | 100 nF ARM_VBUS_FILTER - PROVISIONAL | (unassigned) |
| C9 | /Current Monitoring/ | 100 nF - PROVISIONAL | (unassigned) |
| C10 | /Current Monitoring/ | 100 nF - PROVISIONAL | (unassigned) |
| C11 | /Current Monitoring/ | 4.7 uF - PROVISIONAL | (unassigned) |
| C24 | /Current Monitoring/ | 100 nF 10 V X7R | (unassigned) |
| C25 | /Current Monitoring/ | 100 nF 10 V X7R | (unassigned) |
| C26 | /Current Monitoring/ | 100 nF, 50 V, X7R - PROVISIONAL | (unassigned) |
| C27 | /Current Monitoring/ | 100 nF, 50 V, X7R - PROVISIONAL | (unassigned) |
| C28 | /Current Monitoring/ | 100 nF, 50 V, X7R ORIN_VBUS_FILTER | (unassigned) |
| C29 | /Current Monitoring/ | 100 nF, 50 V, X7R HUB_VBUS_FILTER | (unassigned) |
| R18 | /Current Monitoring/ | 10 ohm PACK_KELVIN_P_FILTER - PROVISIONAL | (unassigned) |
| R19 | /Current Monitoring/ | 10 ohm PACK_KELVIN_N_FILTER - PROVISIONAL | (unassigned) |
| R20 | /Current Monitoring/ | 10 ohm ARM_KELVIN_P_FILTER - PROVISIONAL | (unassigned) |
| R21 | /Current Monitoring/ | 10 ohm ARM_KELVIN_N_FILTER - PROVISIONAL | (unassigned) |
| R22 | /Current Monitoring/ | 1 kOhm 0.5 W PACK_VBUS_SENSE_LIMIT - PROVISIONAL | (unassigned) |
| R23 | /Current Monitoring/ | 1 kOhm 0.5 W ARM_VBUS_SENSE_LIMIT - PROVISIONAL | (unassigned) |
| R24 | /Current Monitoring/ | 4.7 kOhm I2C_SDA_PULLUP - PROVISIONAL | (unassigned) |
| R25 | /Current Monitoring/ | 4.7 kOhm I2C_SCL_PULLUP - PROVISIONAL | (unassigned) |
| R26 | /Current Monitoring/ | 10 kOhm PACK_MON_ALERT_PULLUP - PROVISIONAL | (unassigned) |
| R27 | /Current Monitoring/ | 10 kOhm ARM_MON_ALERT_PULLUP - PROVISIONAL | (unassigned) |
| R36 | /Current Monitoring/ | 10 Ω, 1% - PROVISIONAL | (unassigned) |
| R37 | /Current Monitoring/ | 10 Ω, 1% - PROVISIONAL | (unassigned) |
| R38 | /Current Monitoring/ | 10 Ω, 1% - PROVISIONAL | (unassigned) |
| R39 | /Current Monitoring/ | 10 Ω, 1% - PROVISIONAL | (unassigned) |
| R40 | /Current Monitoring/ | 1 kΩ, 1%, 0.5 W ORIN_VBUS_SENSE - PROVISIONAL | (unassigned) |
| R41 | /Current Monitoring/ | 1 kΩ, 1%, 0.5 W HUB_VBUS_SENSE - PROVISIONAL | (unassigned) |
| TP1 | /Current Monitoring/ | PACK_MON_ALERT_N_TEST | (unassigned) |
| TP2 | /Current Monitoring/ | ARM_MON_ALERT_N_TEST | (unassigned) |
| TP3 | /Current Monitoring/ | PACK_SHUNT_KELVIN_P_TEST | (unassigned) |
| TP4 | /Current Monitoring/ | PACK_SHUNT_KELVIN_N_TEST | (unassigned) |
| TP5 | /Current Monitoring/ | ARM_SHUNT_KELVIN_P_TEST | (unassigned) |
| TP6 | /Current Monitoring/ | ARM_SHUNT_KELVIN_N_TEST | (unassigned) |
| TP15 | /Current Monitoring/ | USB_HUB_SHUNT_KELVIN_P_TEST | (unassigned) |
| TP16 | /Current Monitoring/ | USB_HUB_SHUNT_KELVIN_N_TEST | (unassigned) |
| TP17 | /Current Monitoring/ | ORIN_SHUNT_KELVIN_P_TEST | (unassigned) |
| TP18 | /Current Monitoring/ | ORIN_SHUNT_KELVIN_N_TEST | (unassigned) |
| U1 | /Current Monitoring/ | INA226 PACK MONITOR - 0x40 PROVISIONAL | Package_SO:VSSOP-10_3x3mm_P0.5mm |
| U2 | /Current Monitoring/ | INA226 ARM MONITOR - 0x41 PROVISIONAL | Package_SO:VSSOP-10_3x3mm_P0.5mm |
| U7 | /Current Monitoring/ | INA226 ORIN MONITOR - 0x44 PROVISIONAL | Package_SO:VSSOP-10_3x3mm_P0.5mm |
| U8 | /Current Monitoring/ | INA226 USB HUB MONITOR - 0x45 PROVISIONAL | Package_SO:VSSOP-10_3x3mm_P0.5mm |
| C12 | /Regulators Logic/ | 680uF 25V LM2596 INPUT BULK - PROVISIONAL | (unassigned) |
| C13 | /Regulators Logic/ | 100nF 50V LM2596 INPUT HF - PROVISIONAL | (unassigned) |
| C14 | /Regulators Logic/ | 220uF 16V LOW-ESR LM2596 OUTPUT - PROVISIONAL | (unassigned) |
| C15 | /Regulators Logic/ | 100nF 16V LM2596 OUTPUT HF - PROVISIONAL | (unassigned) |
| C16 | /Regulators Logic/ | 1uF 10V X7R AP2112 INPUT - PROVISIONAL | (unassigned) |
| C17 | /Regulators Logic/ | 1uF 10V X7R AP2112 OUTPUT - PROVISIONAL | (unassigned) |
| C18 | /Regulators Logic/ | 100nF 50V LOGIC_5V_SENSE_FILTER - PROVISIONAL | (unassigned) |
| C19 | /Regulators Logic/ | 100nF 50V MON_3V3_SENSE_FILTER - PROVISIONAL | (unassigned) |
| C20 | /Regulators Logic/ | 1uF 10V X7R | (unassigned) |
| C21 | /Regulators Logic/ | 10uF 10V X7R | (unassigned) |
| C22 | /Regulators Logic/ | 1uF 10V X7R | (unassigned) |
| C23 | /Regulators Logic/ | 10uF 10V X7R | (unassigned) |
| C30 | /Regulators Logic/ | 1 µF, 50 V, X7R | (unassigned) |
| C31 | /Regulators Logic/ | 10 µF, 25 V, X7R | (unassigned) |
| C32 | /Regulators Logic/ | 10 nF, 50 V, C0G or X7R | (unassigned) |
| D10 | /Regulators Logic/ | 1N5824 5A 30V CATCH DIODE - PROVISIONAL | (unassigned) |
| L4 | /Regulators Logic/ | 33uH ISAT>=4.5A LM2596 INDUCTOR - PROVISIONAL | (unassigned) |
| MOD1 | /Regulators Logic/ | XL4016E1 PCB CARRIER - PROVISIONAL | (unassigned) |
| MOD2 | /Regulators Logic/ | ORIN CONVERTER DAUGHTERCARD - TBD-SELECT | (unassigned) |
| MOD3 | /Regulators Logic/ | USB 5V 8A CONVERTER - TBD-SELECT | (unassigned) |
| Q6 | /Regulators Logic/ | 2N7002P - provisional | Package_TO_SOT_SMD:SOT-23 |
| R28 | /Regulators Logic/ | 47k 1% LOGIC_5V_SENSE_TOP - PROVISIONAL | (unassigned) |
| R29 | /Regulators Logic/ | 10k 1% LOGIC_5V_SENSE_BOTTOM - PROVISIONAL | (unassigned) |
| R30 | /Regulators Logic/ | 47k 1% 3V3_SENSE_TOP - PROVISIONAL | (unassigned) |
| R31 | /Regulators Logic/ | 10k 1% 3V3_SENSE_BOTTOM - PROVISIONAL | (unassigned) |
| R32 | /Regulators Logic/ | 26.1k1% | (unassigned) |
| R34 | /Regulators Logic/ | 37.4k 1% | (unassigned) |
| R42 | /Regulators Logic/ | 806 Ω, 1% | (unassigned) |
| R43 | /Regulators Logic/ | 27.4k, 0.1% | (unassigned) |
| R44 | /Regulators Logic/ | 10k, 0.1% | (unassigned) |
| R45 | /Regulators Logic/ | TBD_OVLO_TOP, 0.1% | (unassigned) |
| R46 | /Regulators Logic/ | 10k, 0.1% | (unassigned) |
| R47 | /Regulators Logic/ | 1k, 0.1% | (unassigned) |
| R48 | /Regulators Logic/ | 100k, 0.1% | (unassigned) |
| R49 | /Regulators Logic/ | 1k, 0.1% | (unassigned) |
| RSH3 | /Regulators Logic/ | R_Shunt | (unassigned) |
| RSH4 | /Regulators Logic/ | R_Shunt | (unassigned) |
| TP7 | /Regulators Logic/ | TP_ARM_7V5 | (unassigned) |
| TP8 | /Regulators Logic/ | TP_LOGIC_5V | (unassigned) |
| TP9 | /Regulators Logic/ | TP_MON_3V3 | (unassigned) |
| TP10 | /Regulators Logic/ | TP_ORIN_PWR | (unassigned) |
| TP11 | /Regulators Logic/ | TP_GND | (unassigned) |
| TP12 | /Regulators Logic/ | TP_LOGIC_5V_SENSE | (unassigned) |
| TP13 | /Regulators Logic/ | TP_MON_3V3_SENSE | (unassigned) |
| TP14 | /Regulators Logic/ | TP_USB_5V | (unassigned) |
| TP19 | /Regulators Logic/ | PCB_B_5V_PROT | (unassigned) |
| TP20 | /Regulators Logic/ | PANEL_5V_PROT | (unassigned) |
| U3 | /Regulators Logic/ | LM2596S-5 LOGIC BUCK - PROVISIONAL | Package_TO_SOT_SMD:TO-263-5_TabPin3 |
| U4 | /Regulators Logic/ | AP2112K-3.3 MONITOR RAIL - PROVISIONAL | Package_TO_SOT_SMD:SOT-23-5 |
| U5 | /Regulators Logic/ | TPS2553DBVR-1 | Package_TO_SOT_SMD:SOT-23-6 |
| U6 | /Regulators Logic/ | TPS2553DBVR-1 | Package_TO_SOT_SMD:SOT-23-6 |
| U9 | /Regulators Logic/ | TPS259480LYWPR | (unassigned) |
| C33 | /Connectors/ | 10nF - PROVISIONAL | (unassigned) |
| C34 | /Connectors/ | 100nF - PROVISIONAL | (unassigned) |
| C35 | /Connectors/ | 100nF - PROVISIONAL | (unassigned) |
| J2 | /Connectors/ | DRIVE_PWR_OUT | (unassigned) |
| J3 | /Connectors/ | ARM_PWR_OUT | (unassigned) |
| J4 | /Connectors/ | ORIN_PWR_OUT | (unassigned) |
| J6 | /Connectors/ | USB_HUB_PWR | (unassigned) |
| J7 | /Connectors/ | AUX_5V_PWR | (unassigned) |
| J8 | /Connectors/ | PANEL_UI | (unassigned) |
| J9 | /Connectors/ | PANEL_SAFETY_SWITCHES | (unassigned) |
| J10 | /Connectors/ | PCB_B_POWER_CONTROL | (unassigned) |
| J11 | /Connectors/ | ORIN_POWER_BUTTON_TBD | (unassigned) |
| Q7 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q8 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q9 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q10 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q11 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q12 | /Connectors/ | PMV20XNE - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| Q13 | /Connectors/ | BC847B - PROVISIONAL | Package_TO_SOT_SMD:SOT-23 |
| R50 | /Connectors/ | 22k - PROVISIONAL | (unassigned) |
| R51 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R52 | /Connectors/ | 22k - PROVISIONAL | (unassigned) |
| R53 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R54 | /Connectors/ | 22k - PROVISIONAL | (unassigned) |
| R55 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R56 | /Connectors/ | 4.7k - PROVISIONAL | (unassigned) |
| R57 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R58 | /Connectors/ | 1k - PROVISIONAL | (unassigned) |
| R59 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R60 | /Connectors/ | 220 ohm - PROVISIONAL | (unassigned) |
| R63 | /Connectors/ | 10k,1% - PROVISIONAL | (unassigned) |
| R64 | /Connectors/ | 1k - PROVISIONAL | (unassigned) |
| R65 | /Connectors/ | 10k,1% - PROVISIONAL | (unassigned) |
| R66 | /Connectors/ | 20k,1% - PROVISIONAL | (unassigned) |
| R67 | /Connectors/ | 10k,1% - PROVISIONAL | (unassigned) |
| R68 | /Connectors/ | 3.6k - PROVISIONAL | (unassigned) |
| R69 | /Connectors/ | 220 ohm,1% - PROVISIONAL | (unassigned) |
| R70 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R71 | /Connectors/ | 10k - PROVISIONAL | (unassigned) |
| R72 | /Connectors/ | 8.2k - PROVISIONAL | (unassigned) |
| R73 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| R74 | /Connectors/ | 100k - PROVISIONAL | (unassigned) |
| U10 | /Connectors/ | TLV1702AIDGKR - PROVISIONAL | (unassigned) |
| U11 | /Connectors/ | TLV803EA29DBZR - PROVISIONAL | (unassigned) |
| U12 | /Connectors/ | VOS617A-4T - PROVISIONAL | (unassigned) |
