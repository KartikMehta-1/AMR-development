# PCB-A: manual replacement of the Orin boost circuit

Prepared 2026-10-31 for Kartik. This is a schematic-development recipe, not an instruction to energize or order the board. Kartik performs the working-project edits. Supporting library assets are prepared separately; their acceptance report must pass before U14 is placed.

## 1. Back up and load the libraries

1. Save all KiCad editors and close them. In File Explorer copy the complete project folder, including its local libraries, to a dated backup. Keep the original as the working project; do not open the backup for these edits.
2. From this guide's folder, copy `AMR_Orin_Input.kicad_sym` and the entire `AMR_Orin_Input.pretty` directory into the working project directory (beside `AMR_Power_Safety_A.kicad_pro`). Only use them after the accompanying physical-map/library acceptance report is available and passes.
3. Open the working project and Schematic Editor. Preferences > Manage Symbol Libraries > Project Specific Libraries > Add existing library: select the copied symbol library. Nickname: `AMR_Orin_Input`.
4. Preferences > Manage Footprint Libraries > Project Specific Libraries > Add existing library: select the copied `.pretty` directory. Nickname: `AMR_Orin_Input`.
5. In Choose Symbol, confirm `AMR_Orin_Input:TPS259824LNRGER` is available. Do not substitute the old TPS26630 symbol or a generic single-exposed-pad QFN footprint. Close the chooser without placing yet.

## 2. Rename the sheet, keeping its filename

In the root schematic hover over the Orin Converter sheet box and press E. Set Sheet name to `Orin Input Protection`. Keep Sheet file `08_orin_converter.kicad_sch`. Open that sheet.

## 3. Retain nine useful components and remove the old circuit

Retain these existing symbols, with their references unchanged:

| Reference | New value and role |
|---|---|
| C51 | 10 uF, 50 V; input ceramic capacitor |
| C70 | 100 nF, 50 V; input ceramic capacitor |
| C83 | 10 uF, 50 V; output ceramic capacitor |
| C84 | 100 nF, 50 V; output ceramic capacitor |
| C85 | CHANGE to 4.7 nF, C0G, 50 V; startup ramp capacitor |
| R112 | CHANGE to 182 ohm, 1%; current setting |
| R113 | CHANGE to 100 kohm, 0.1%; upper undervoltage resistor |
| R114 | CHANGE to 13 kohm, 0.1%; lower undervoltage resistor |
| R115 | CHANGE to 1 kohm, 1%; local IMON termination |

Remove the following only from sheet 08:

- MOD2, old U14, Q14, D14 and L6.
- R100 through R111, and R116 through R119.
- C50, C52, C53, C54, C55, C71, C72, and C73 through C82.
- Old boost/protection wires, junctions, no-connect markers, local labels, three old PWR_FLAG symbols and obsolete explanatory text.

Keep the three hierarchical labels for input, output and PACK_NEG, moving them clear before deleting old wiring if helpful. The retained symbols must have no old wires remaining. Do not box-delete across the retained symbols. Wires that merely cross without a junction remain separate nets.

Press E on each changed passive. Update its value and remove the obsolete MPN/Manufacturer Part Number fields; leave the replacement MPN TBD until the new procurement choice is entered. Do not leave a 4.7 kohm part number on R112 after changing it to 182 ohm, for example. Keep the existing 0805 resistor/capacitor and 1210 ceramic footprints where unchanged and appropriate. These are unpolarized ceramic capacitors.

## 4. Place the three new devices

| Reference | Symbol | Value / manufacturer part | Footprint |
|---|---|---|---|
| U14 | AMR_Orin_Input:TPS259824LNRGER | TPS259824LNRGER | AMR_Orin_Input:TI_RGE0024M_QFN24_4x4mm_2EP |
| D15 | Device:D_Zener | SMBJ15A-E3/52, Vishay | Diode_SMD:D_SMB |
| D16 | Device:D_Schottky | B540C-13-F, Diodes Incorporated | Diode_SMD:D_SMC |

The installed `Device:D_TVS` is BIDIRECTIONAL, so use the unidirectional `Device:D_Zener` representation for SMBJ15A. Both selected diode symbols have pin 1=K and pin 2=A. The striped physical end is the cathode.

Set U14's Reference to U14 after deleting the old U14; confirm no duplicate reference. The new symbol's default Footprint field is blank: press E and explicitly assign the exact footprint listed above. Update U14 and both diodes' manufacturer/MPN fields. Use short values on the drawing and longer explanations as nearby text.

Arrange source on the left, U14 centrally, output on the right, and its setting components below it. Keep local series components and their connected IC pins together and visibly wired. Use the same electrical grid as the rest of the sheet (50 mil / 1.27 mm is suitable).

## 5. Wire the main power path

All entries below refer to the NEW TPS259824LNRGER, not the old TPS26630. The two underside contacts are separately numbered 25 and 26 in the supplied library.

| U14 contacts | Function | Connection |
|---|---|---|
| 1, 2, 3, 16, 25 | Input, including input underside pad | ORIN_BATT_FUSED_POS |
| 17 through 24 | Output | ORIN_PROTECTED_POS |
| 4, 5, 14, 26 | Return, including ground underside pad | PACK_NEG |

Draw a visible input bus joining every input contact and a visible output bus joining every output contact. Wire ground contacts to the common PACK_NEG return. Attach hierarchical labels to the input, output and return wires, not near them without contact.

Input hierarchical label: rename `ORIN_CONV_FUSED_POS` to `ORIN_BATT_FUSED_POS` (Input type).
Output hierarchical label: rename `ORIN_CONV_OUT_POS` to `ORIN_PROTECTED_POS` (Output type).
Return hierarchical label: keep `PACK_NEG` (Passive type).

There must be no direct wire joining the two positive buses around U14.

## 6. Wire capacitors and suppression diodes

| Part | First terminal | Second terminal |
|---|---|---|
| C51, 10 uF | Input positive bus | PACK_NEG |
| C70, 100 nF | Input positive bus | PACK_NEG |
| D15, SMBJ15A | Pin 1/K to input positive bus | Pin 2/A to PACK_NEG |
| C83, 10 uF | Output positive bus | PACK_NEG |
| C84, 100 nF | Output positive bus | PACK_NEG |
| D16, Schottky | Pin 1/K to output positive bus | Pin 2/A to PACK_NEG |

Both diodes are in parallel with the supply and normally reverse-biased. They are not series elements carrying the normal compute current. Keep these parts visibly adjacent to their corresponding bus on the schematic; their short PCB current loops will matter during layout.

## 7. Wire every control pin

| U14 pin | Wiring |
|---|---|
| 6, EN/UVLO | R113/R114 midpoint |
| 7, ITIMER | No-connect marker, initially |
| 8, ILIM | R112, 182 ohm, to PACK_NEG |
| 9, IMON | R115, 1 kohm, to PACK_NEG; no STM connection |
| 10, RETRY_DLY | PACK_NEG; fault latch-off configuration |
| 11, NRETRY | PACK_NEG; retry count is overridden by grounded RETRY_DLY |
| 12, LDSTRT | PACK_NEG; unused load handshake disabled |
| 13, PG | No-connect marker; unused status output |
| 15, dVdt | C85, 4.7 nF, to PACK_NEG |

The undervoltage chain is:

```text
ORIN_BATT_FUSED_POS -- R113 100k --+-- R114 13k -- PACK_NEG
                                |
                             U14 pin 6
```

Local labels are optional: `ORIN_UVLO` at pin 6, `ORIN_ILIM` at pin 8, `ORIN_IMON_LOCAL` at pin 9, `ORIN_DVDT` at pin 15. Keep them REGULAR/local, with visible wires to the nearby support parts. Do not add these as root sheet pins.

Use Q to place intentional no-connect markers exactly on pins 7 and 13. Do not put no-connect markers on unused-looking power contacts; they must all be wired. Do not ground pin 7. Do not connect EN/UVLO directly to the battery.

Add one PWR_FLAG on the input bus if it has no other power-driving symbol. Do not add a redundant flag to the output when the supplied symbol already has one power-output contact. PACK_NEG's existing project-wide power source declaration remains in Pack Entry; do not add another ground power-output flag unnecessarily.

## 8. Reconnect sheets 02, 06 and the root

1. Sheet 02: change the F6 output hierarchical label to `ORIN_BATT_FUSED_POS`. F6 input remains `SYS_BUS_POS`. Mark F6 as a **10 A candidate pending fuse/wire coordination**; update its old 15 A element MPN if entering the new element choice. Keep the holder footprint.
2. Sheet 06: change BOTH the incoming hierarchical label and the local label attached to RSH3 pin 1 from `ORIN_CONV_OUT_POS` to `ORIN_PROTECTED_POS`.
3. Keep RSH3 pin 4 on `ORIN_PWR_POS`; pin 2 on `ORIN_SHUNT_KELVIN_P`; pin 3 on `ORIN_SHUNT_KELVIN_N`. Keep its 10 mohm / 1 W / four-terminal identity initially.
4. Root: edit the Branch Fuses sheet's old Orin output pin to `ORIN_BATT_FUSED_POS`; edit sheet 08's corresponding input pin to the same name.
5. Root: edit sheet 08's output pin to `ORIN_PROTECTED_POS`; edit Regulators Logic's corresponding input pin to the same name.
6. Rename the root wires' labels to match their new names. Keep the existing two routes: Branch Fuses -> Orin Input Protection -> Regulators Logic. Check that each sheet pin still touches its wire.
7. Keep `PACK_NEG` connected to sheet 08. Do not delete and recreate the sheet box merely to rename it.

There are no new pins for sheet 05 or sheet 07. J4 pin 1 remains ORIN_PWR_POS; J4 pin 2 remains PACK_NEG. U7 and its I2C/address circuitry stay unchanged.

## 9. Update the explanations

Replace the old boost explanation with this short text:

> Orin receives protected battery voltage; there is no 19 V boost stage. U14 controls startup and responds to overload, short-circuit and excessive input voltage. R112 sets the nominal current threshold; R113/R114 set undervoltage behavior; C85 sets startup slew. D15 suppresses input spikes and D16 suppresses negative output spikes. RSH3 and U7 measure the compute branch. Component settings and startup/transient performance require prototype qualification.

Also correct the root and sheet 06 notes that still describe MOD2 or a 19 V converter. Label the fuse, limits and capacitor settings provisional. Keep Orin graceful power-button wiring separate from U14. Compute remains supplied through actuator E-stop; normal UI Disable does not switch this branch off.

## 10. Save and check before PCB transfer

1. Save All.
2. Search for `ORIN_CONV_FUSED_POS`, `ORIN_CONV_OUT_POS`, `ORIN_RAW_19V`, and `LM51551` in the root plus child sheets. Retired circuit labels must not remain electrically attached. Historical explanatory text must be updated or clearly identified.
3. Run ERC from the root across the full hierarchy. Investigate new findings; do not add power flags indiscriminately to silence errors.
4. Inspect the three parent/child interfaces and verify no unintended input/output bypass, no positive-to-ground short, correct diode polarity and all physical U14 power contacts wired.
5. Check references and BOM fields. Sheet 08 should contain 12 physical components: U14, D15, D16, C51, C70, C83, C84, C85, R112, R113, R114, R115. Power flags do not count as assembled components.
6. Export/review sheets 02, 06, 08 and the root for readable text and wire routing. Ask for saved-file review after these manual steps. Do not run Update PCB from Schematic until the new circuit and library assignments are reviewed together.

The 182 ohm setting has nominal 8.13 A current limiting; its full-temperature limits are not exactly 8 A. The prior 90 W transient reservation is not yet demonstrated. The existing 10 mohm INA226 channel saturates above approximately 8.192 A; that measurement limit does not set U14's protection threshold. The TVS is not a guaranteed 19 V carrier clamp, and this IC is not an ideal diode/reverse-current blocker. Carrier input-current capability, startup capacitance, hot-start thermal behavior, transient containment and fuse/cable ratings remain qualification items.

Sources: [TI TPS25982 functional datasheet](https://www.ti.com/lit/ds/symlink/tps25982.pdf), [TI RGE0024M mechanical drawing](https://www.ti.com/lit/pdf/qfnd572), [Vishay SMBJ TVS datasheet](https://www.vishay.com/docs/88392/smbj.pdf), [Diodes B540C](https://www.diodes.com/part/view/B540C).
