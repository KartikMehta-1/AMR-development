# Pending physical PCB-A converter handoff

2026-10-13. Schematic-derived intent, NOT applied board placement, fabrication
BOM, order approval or an assembled rating. Source: final native exported
`after.net`, SHA256e0be17fcd9c5c25b04a9910988dc9b52f33effca80effa774e3c2569bbf4ed6b.
The exact exported graph is checked by `verify_integration.py`.

## Inventory delta

Saved PCB-A has190placed footprints. Replace ONLY its MOD2/MOD3 adapter
footprints with the8-part Orin and15-part USB circuits below. Add21support
parts, retain MOD2/MOD3 references for the raw modules, giving211target
footprints. This is a target, not a current-board count or supported sync plan.
Keep all other placements/artwork/routing, MOD1, board-only items and current
240x180/four-layer staging intent. Do not refresh unrelated library artwork.

Do not import either standalone converter's J1/J2 headers, four mounting holes,
board outline, harnesses or separate-board stackup. Main PCB-A connector refs
J1/J2 are unrelated and remain. Obsolete MOD2/MOD3 adapter lands leave PCB-A;
their shared library definition stays because unchanged MOD1 still uses it.
The retained standalone converter projects are test/reference designs only.

| PCB-A refs | Source refs | Exact selected MPN | Value | Assigned footprint |
| --- | --- | --- | --- | --- |
| MOD2 | Orin U1 | I1C2W010A120V-001-R | i1C2W010A120V-001-R | Orin_Candidates:TDK_i1C_6Pin_TOP_rev6_DRAFT |
| C50 | Orin C1 | UPW1H221MPD6 | 220uF 50V | Capacitor_THT:CP_Radial_D10.0mm_P5.00mm |
| C51,C52,C54,C55 | Orin C2,C3,C5,C6 | C3225X7R2A106K250AC | 10uF 100V | Capacitor_SMD:C_1210_3225Metric |
| C53 | Orin C4 | UPW1H331MPD | 330uF 50V | Capacitor_THT:CP_Radial_D10.0mm_P5.00mm |
| R90 | Orin R1 | RC0603JR-070RL | 0R FIT = ON | Resistor_SMD:R_0603_1608Metric |
| MOD3 | USB U1 | TPSM63610RDFR | TPSM63610RDFR | USB_Candidates:TI_RDF0022A_MakerLand_DRAFT |
| C56 | USB C1 | UPW1H101MPD | 100uF 50V | Capacitor_THT:CP_Radial_D8.0mm_P3.50mm |
| C57,C58 | USB C2,C3 | GRM32ER71H106KA12L | 10uF 50V | Capacitor_SMD:C_1210_3225Metric |
| C59-C62 | USB C4-C7 | GRM32ER71A476ME15L | 47uF 10V | Capacitor_SMD:C_1210_3225Metric |
| C63 | USB C8 | C0805C104K5RACTU | 100nF 50V | Capacitor_SMD:C_0805_2012Metric |
| C64 | USB C9 | C0805C220J5GACTU | 22pF C0G | Capacitor_SMD:C_0805_2012Metric |
| R91 | USB R1 | TNPU0805100KBZEA00 | 100k 0.1% | Resistor_SMD:R_0805_2012Metric |
| R92 | USB R2 | TNPU0805249RBZEA00 | 249R 0.1% | Resistor_SMD:R_0805_2012Metric |
| R93 | USB R3 | TNPU080524K6BZEA00 | 24.6k 0.1% | Resistor_SMD:R_0805_2012Metric |
| R94 | USB R4 | CRCW080515K8FKEA | 15.8k 1MHz | Resistor_SMD:R_0805_2012Metric |
| R95 | USB R5 | CRCW0805100RFKEA | 100R BOOT | Resistor_SMD:R_0805_2012Metric |

## Exact endpoints and rule binding

Actual exported global rail names are:

- `/Branch Fuses{slash}ORIN_CONV_FUSED_POS`: F6.2 to MOD2.1/C50-C52 positives.
- `/Regulators Logic{slash}ORIN_CONV_OUT_POS`: MOD2.6 to C53-C55 positives
  and RSH3.1; preserve downstream Orin path.
- `/Branch Fuses{slash}USB_AUX_FUSED_POS`: F8.2 to MOD3.1/.18/.17 and C56-C58.
- `/Regulators Logic{slash}USB_5V`: MOD3.9/.10/.5 to C59-C63 positives,
  C64.1/R91.1 and U9.5/.12. This is BEFORE U9/RSH4, not hub output.
- `/Arm Safety{slash}PACK_NEG`: the shared common return, not an arm-only
  ground despite its canonical exported name.

The only two legacy net-name changes are root aliases for raw regulated
outputs: `/Regulators Logic/ORIN_CONV_OUT_POS` and `/Regulators Logic/USB_5V`
become the corresponding `{slash}` names above. `get_netclasses(saved)`
reports only Default and no patterns, orphan patterns or unmatched patterns.
Thus no existing explicit netclass assignment is lost by either alias.
The only saved `.kicad_dru` condition names U10's internal pads; it has no
net-name dependency. Read-only evidence: `netclass-alias-readback.json`.
The initial readback reported an incomplete tuning_profile. Host KiCad10close
later added an empty tuning_profile plus other schema/default/severity fields;
the fresh readback still has no patterns and unchanged clearance/width/via
settings. See `post-close-metadata-diff.json`: project COMPATIBILITY_HOLD is
separate from graph/alias PASS. No manual rule repair or qualification occurred.

## Placement/routing constraints carried forward

No absolute coordinates are approved in this packet. Do not copy the
daughtercard's family-grouped staging as proof of completed power-loop layout.

- Orin: local C51/C52 at input and C54/C55 at output, C50/C53 close to their
  respective rails. Keep solid common return under the module and short quiet
  R90 enable return. MOD2.5 stays NC/default12V; no new GPIO or trim network.
  Preserve reviewed TOP-view land, hole/pad proposal and mechanical process HOLD.
- USB: C57/C58 close to VIN1/18 and C59/C60 close to VOUT9/10, with remaining
  output bank and C63 local. Arrange quiet feedback return without carrying
  full power current through AGND sensing copper. R91/R92/R93/C64 at FB8;
  C64 spans the COMPLETE upper chain. R95 locally bridges RBOOT2/CBOOT3;
  R94 locally serves RT12. VCC6 feeds MODE15 ONLY. All repeated power/return
  pads connect; SPSP14 returns. PG13/SW4/NC16 remain isolated. Preserve all
  custom power-pad geometry, exposed-pad paste windows and process HOLD.
- Never remote-compensate across U9, shunts or output wiring, connect raw USB
  output directly to J6, bypass F6/F8/RSH3/U9/RSH4, or import separate OV/RevB/
  startup candidates. U9/Q6/R45 and service behavior remain unchanged.

## Gate before any board mutation

Exact live canonical binding and a conflict-free supported dryrun are required.
Review its actual identity/artwork changes and all21additions BEFORE applying
its exact plan revision. No relink-by-reference, UUID stripping, guard bypass,
unmerged tool patch or custom-pad simplification. After a genuine sync, require
211inventory/pad-net/identity readback, placement and full saved DRC/parity,
plus current native/render hashes. Preserve the old backup/evidence and record
applied versus pending work. DRC errors and carrier/load/inrush/copper/thermal/
process/U9/backfeed/OV holds preclude fabrication or energizing.
