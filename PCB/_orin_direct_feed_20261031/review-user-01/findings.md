# Saved schematic review — 2026-10-31

Scope: manual Orin direct-feed replacement on sheet08, affected root interfaces, full-root exported connectivity and ERC. Read-only review; no active schematic/PCB edits.

## Functional corrections

1. R112 is saved as `182k 1%`. Required value is182ohm1%, not182kohm. Current-limit programming is wrong.
2. R113 upper terminal remains on the isolated `ORIN_RAW_19V` net, connected to no supply. Its midpoint correctly reaches U14pin6 through ORIN_EF_UVLO, and R114 correctly reaches PACK_NEG. Connect R113's upper terminal to the input bus feeding U14pins1/2/3/16/25. Move the divider beside U14 and wire visibly to avoid leaving an obsolete label island.

## Remaining cleanup

- R115 has no footprint. Restore `Resistor_SMD:R_0805_2012Metric`.
- Four Manufacturer Part Number fields remain stale: R112=`RT0805BRD074K7L`; R113=`RT0805BRD07140KL`; R114=`RT0805BRD0710KL`; C85=`C0805C104K5RACTU`. Their separate MPN fields are blank, which does not clear the stale second field. Clear/update both. Add manufacturer/MPN metadata for new U14/D15/D16 when finalizing the BOM.
- ERC has0errors/3warnings. Two refer to a dangling/off-grid wire endpoint near R112 at(116.205,78.74)mm; redraw/remove the extra stub on the schematic grid. The third is the isolated ORIN_RAW_19V label at R113.
- Root and child interfaces still consistently use ORIN_CONV_FUSED_POS/ORIN_CONV_OUT_POS, so the present power path is connected. Complete the intended renames to ORIN_BATT_FUSED_POS/ORIN_PROTECTED_POS across child labels, root pins and root labels. Root labels have existing sheet prefixes; preserve matching prefixes on both ends.
- F6 still reads15A ORIN CONVERTER INPUT. The proposed10A direct-feed candidate and description have not yet been entered; rating remains subject to coordination.
- Move R113/R114 and C85 into the main block. The current full sheet has excessive separation; local connections would be easier to understand as wires. Add the replacement-circuit explanatory note.

## Confirmed correct

- Exactly12 assembled parts remain on sheet08, plus one input PWR_FLAG; obsolete boost components removed.
- New U14 symbol and two-exposed-pad footprint assigned correctly.
- All input/output/return contacts correctly connected, including pad25=input and pad26=PACK_NEG.
- Pins7/13 intentionally NC; pins10/11/12 correctly grounded. C85 reaches pin15 and PACK_NEG; R115 reaches pin9 and PACK_NEG.
- D15/D16 polarity and input/output capacitor connections correct.
- F6->U14->RSH3->J4 continuity and Kelvin signals preserved. No unintended input/output bypass or positive-to-ground short in the exported graph.
- Connectivity among all211 retained non-Orin references matches the prior canonical netlist; no missing references or changed external groups.

Evidence: `current.net`, `erc.json`, `sheet08.png`, `root.png` in this directory. Electrical verdict FINDINGS; visual verdict FINDINGS for sheet08. Root reviewed; other sheets were not re-rendered in this bounded review. No hardware tests or manufacturing readiness implied.
