# Orin converter candidate handoff —2026-10-31

Scope: candidate Sheet08 and new candidate-local Orin_CostMigration library.
No canonical schematic/PCB changed by this builder. Placement, routing,
procurement, power-up and fabrication release remain outside this handoff.

## Saved result and checks

Candidate Sheet08 SHA256:
`db3f097f361106e9d157bdbd95a5ca92ea0e42de05df1bc95ceb61b73a3eb22e`.
The exact native operations/layout/metadata are captured in
`orin-build-operations.json` for guarded MCP replay by the canonical writer;
this JSON is not a native text patch. It includes the three old hierarchical
label UUIDs and the final replacement ports. Preserve the sheet's own UUID
and hierarchy instances during integration.

-47 physical components plus3 power flags;141 wires,68 labels including3
 hierarchical ports,2 junctions,14 no-connect markers and4 functional notes.
-`candidate-orin-final-erc.json`: direct native root ERC0errors/0warnings.
-`candidate-orin-final-translation.json`:55 independent recipe checks PASS.
-`candidate-orin-final-external.json`:192 retained non-converter references'
 connectivity and named interfaces preserved;258 total electrical components
 and177 nets in the candidate root, including the USB replacement.
-Independent reviewer additionally checked26 capacitor/COMP/exclusive-switch
 relationships and the final readable PNG: PASS for schematic integration.
-`candidate-orin-bom.csv` contains selected MPNs/footprints. Optional snubber
 R120/C86 omitted rather than assigning a fake native DNP attribute.

## Reference map

| Ref | Function |
|---|---|
|MOD2|LM51551DSSR boost controller|
|U14|TPS26630RGER output eFuse|
|Q14 / D14 / L6|CSD18540Q5B switch / STPS20L60CT rectifier / SRP1770TA-6R8M inductor|
|R100|8mohm source current sense|
|R101–R105|Raw bleeder / gate series / gate-source pulldown / BIAS filter / CS filter|
|R106–R108|Controller UVLO upper/lower and RT|
|R109–R111|Raw output feedback upper/lower and COMP series|
|R112|Output current-limit setting|
|R113–R119|eFuse UVLO,150k+2.49k OVP, and PGTH divider networks|
|C50/C51/C52/C70|Boost input bulk/local bank|
|C53/C71/C54/C55/C72|Raw output bulk/local bank|
|C73/C74 / C75/C76|BIAS bypass / VCC bypass|
|C77–C81|CS filter / UVLO bypass / soft start / COMP series / COMP HF|
|C82–C85|eFuse input bypass / protected output local pair / dVdT|

All revised precision resistors use the approved Yageo0.1% family; OVP upper
series pair150k+2.49k. R103's lower terminal is explicitly Q14 source above
R100, not the common return. The initial translation finding was fixed and
fresh exports checked. Output port is on the eFuse output at556.26,73.66;
it no longer sits across the raw bank's bleeder wire.

## Accepted symbol/physical lead mapping

LM51551 uses TI datasheet RevE pin table and DSS0012B maker drawing4218908/A
01/2017, saved `evidence/lm51551.pdf`, rendered pages44–46. Stock
`Package_SON:WSON-12-1EP_3x2mm_P0.5mm_EP1x2.65` queried through MCP matches
maker component-top PCB land. Twelve lead lands0.5x0.25mm,0.5mm pitch,
rows1.9mm apart; EP13 is1x2.65mm. Two separate paste-only0.95x1.17mm
windows atY±0.685mm. No invented exposed-pad number or generic mismatch.

|Physical lead|Function = symbol pin|Footprint X/Y mm, component-top view|
|---:|---|---|
|1|BIAS|-0.95,-1.25|
|2|VCC|-0.95,-0.75|
|3|GATE|-0.95,-0.25|
|4|PGND|-0.95,+0.25|
|5|CS|-0.95,+0.75|
|6|COMP|-0.95,+1.25|
|7|AGND|+0.95,+1.25|
|8|FB|+0.95,+0.75|
|9|SS|+0.95,+0.25|
|10|RT|+0.95,-0.25|
|11|PGOOD|+0.95,-0.75|
|12|UVLO/EN/SYNC|+0.95,-1.25|
|13|Exposed AGND|0,0|

CSD18540Q5B TI SLPS488B RevApril2017 pp8–9, saved
`evidence/csd18540q5b.pdf`, maker-copper readback independently checked.
Stock generic TDSON source lands were not accepted: the new project footprint
uses exact larger1.372x0.710mm maker source/gate lands. Drawing is component
top PCB pattern rotated180degrees relative to the usual source-left library.

|Physical lead|Function / symbol / logical pad|X/Y mm|
|---:|---|---|
|1|Source /1 /1|+2.770,+1.905|
|2|Source /2 /2|+2.770,+0.635|
|3|Source /3 /3|+2.770,-0.635|
|4|Gate /4 /4|+2.770,-1.905|
|5|Drain /5 /5|Left upper tongue,-3.161,-1.905|
|6|Drain /grouped5 /5|Left tongue,-3.161,-0.635|
|7|Drain /grouped5 /5|Left tongue,-3.161,+0.635|
|8|Drain /grouped5 /5|Left lower tongue,-3.161,+1.905|
|Thermal metal|Drain /grouped5 /5|Main3.85x4.52mm rectangle centered-0.941,0|

Footprint contains9 copper primitives:4 source/gate plus5 common-drain
primitives, and8 paste-only windows. Five symbol pins represent8 physical
leads plus common drain metal; repeated drain potentials are intentional.
**Stencil alternative remains a process HOLD**: the eight inner windows
and source-pad paste are not asserted to duplicate the full maker stencil
pattern, which additionally shows small drain-tongue apertures. No copper
geometry qualification is inferred from paste coverage. No new3D model.

STPS20L60CT uses the exact ST archived July1999Ed1A drawing acquired and
visually checked by the independent reviewer, `evidence/stps20l60ct-farnell.pdf`
and `stps20l60ct-maker-pinout.png`. Viewed from the marked TO220AB front,
left1=A1, middle2=common cathode/tab, right3=A2. New symbol explicitly uses
1=A1,2=K_TAB,3=A2 with stock `TO-220-3_Vertical` matching left-to-right
physical pad numbers. Old rating data does not close hot qualification.

TPS26630RGER stock symbol and exact RGE0024H24+EP25 land retain the reviewed
TI pin map in the circuit recipe. NC19–24 remain NC; EP25 common ground.
Its0.2mm thermal-drill/via process needs PCB Power DFM confirmation. No
claim of through-hole current capacity or via-in-pad process approval.

Native saved schematic render inspected; independent library copper readback
checked. Disposable **placed PCB-footprint** visual inspection and actual
mask/paste/stencil manufacturing qualification must be completed by the native
PCB owner before placement/fabrication acceptance; this builder did not modify
any candidate or canonical PCB.

## Preserved limits

Core sizing75W does not establish75W delivered. Keep63W allocation and
approximately67W lower-corner protected delivery. Carrier limits remain
unknown;19V provisional. Dynamic OV, nuisance threshold tolerance, uncontrolled
input/raw capacitor precharge, source/BMS/fuse/contact coordination, loop
stability, reverse supply paths and thermal qualification remain open.

Next owner: cost_finish performs guarded native canonical Sheet08 replay,
library resolution/readback, fresh root checks and targeted PCB transfer.
