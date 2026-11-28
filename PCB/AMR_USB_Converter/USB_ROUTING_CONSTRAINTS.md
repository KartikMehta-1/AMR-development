# USB daughtercard routing preparation

2026-10-13. Proposed routing requirements, NOT completed routing or stackup approval.
Applies only to `USB_5V_Daughtercard_DRAFT`; current board has no tracks/vias/zones.
The current70x95mm placement is a nominal fit/readability checkpoint. A clean
placement DRC does not establish correct power-loop layout.

## Source and physical boundary

Manufacturer TPSM63610 RevA Figure8-18/page32 was visually inspected, together
with the reviewed nominal22-pad maker land. Its drawing places local input/output
caps adjacent to the corresponding terminals, with ground-plane connection and
thermal spreading close to PGND/output. This is guidance, not evidence that the
current unrouted draft has the same electrical/thermal performance.
[Maker datasheet](https://www.ti.com/lit/ds/symlink/tpsm63610.pdf).

## Routing order and acceptance

1. Refine local placement before routing: C2/C3 at VIN1/18, C4/C5 at VOUT9/10;
   keep remaining output bank and both returns compact. Short/broad local power
   paths take priority over the present family grouping or silkscreen appearance.
2. Treat AGND/PGND as the SAME electrical return with quiet local feedback return
   and current return arranged per maker guidance. No ground island or sensing
   trace may carry the full input/output current. An adjacent continuous return
   plane is the four-layer intent; layer thickness/copper must be agreed first.
3. Reposition R1/R2/R3/C9 close to FB8 before routing that quiet loop; C9 crosses
   the COMPLETE upper chain. Sense local output before J2/harness/U9/shunt, never
   compensate voltage across the protected branch or move its sense endpoint.
4. Route R5 between RBOOT2/CBOOT3 locally. R4 to RT12 and AGND, VCC6 to MODE15
   and SPSP14 to return remain local low-current paths. SW4 stays NC: do not
   invent a large switch-node copper region or external load on VCC.
5. Connect EVERY repeated power leg of both headers and every repeated module
   power/return pad. Six header solder legs are two electrical poles, not six
   independently usable outputs. Keep supported input/output harness polarity
   and physical coding distinct from the positive-only external main-fuse loop.
6. Thermal vias near PGND/output require a specified assembler-approved via/drill/
   fill/tent process. Do not put unqualified open holes into solder pads or change
   the reviewed paste pattern to hide solder starvation. Raw stencil coverage is
   nominal only; process and sample joint acceptance remain open.
7. Budget the complete supply AND return path: U9, RSH4, all contacts/terminations,
   daughtercard/main copper, both harness conductors and hub lead. Prior≤35mohm
   at6A target is a conditional voltage-drop screen, not a guaranteed catalog
   assembly resistance. Trace width alone cannot close it; evaluate hot/aged
   resistance and actual fault current/fuse clearing before ampacity freeze.
8. After each routing section: fresh pad-net/parity/DRC, remaining connection
   count, local/current return and visual checks. At completion: copper-fill
   connectivity/clearance, PCB process review, schematic BOM/assembly alignment,
   loop/thermal/current/fault/EMI qualification; no hardware readiness from DRC.

## Not silently resolved

The independent primary-OV design is not yet integrated into PCB-A; main R45 is
unchanged. Startup/brownout/dynamic fault energy and actual hub backfeed/voltage
capability remain open. Converter regulation, output-bank effective capacitance,
6Aprotected delivery and8Areserve cooling require assembled evidence. No copper
weight, thermal-via count or fabrication files are released by this plan.
