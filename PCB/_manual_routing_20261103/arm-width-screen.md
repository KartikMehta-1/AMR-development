# Arm converter path — provisional manual-routing sizes, 3 November 2026

For short F.Cu runs on the configured70um outer-copper stackup, propose3.0mm nominal for the fused battery-to-MOD1 input path and4.0mm nominal for the complete MOD1 7.5V output-to-arm-connector path, including its fuse/relay/shunt connections. This proposal is conditional on **no more than50mm total PCB positive-conductor length per path**, excluding contact/shunt/harness/module losses. It is not50mm for each individual segment of the output chain.

## Assumptions and comparison

Retain the project70um minimum finished copper assumption and20% etched-width-loss screen. Use a20C allowable self-heating rise for this proposed power corridor, provisional60C local baseline and resistance calculated conservatively at80C. Legacy IPC-2221 external-trace fit is the same preliminary method used for the drive corridor, not a measured or IPC-2152/four-layer thermal result. No inner-layer electrical/thermal assistance is credited.

|Path|Screening current|Nominal width|Screened etched width|Model rise|Copper-only drop at50mm/80C|Drop budget|
|---|---:|---:|---:|---:|---:|---:|
|F4 fused output to MOD1 IN+|7.5A stress case|3.0mm|2.4mm|10.13C|47.56mV|50mV|
|MOD1 OUT+ through the arm power chain to J3+|5A continuous ceiling screen|4.0mm|3.2mm|2.51C|23.78mV|25mV|

Output is wider despite the lower screening current because its regulated-rail voltage-drop budget is tighter. The7.5A input stress case is a conservative branch screen, not predicted normal battery current or an instantaneous fuse limit. The5A output screen comes from the existing provisional XL4016 sustained-current ceiling, not proof of5A delivered at temperature, a measured arm requirement, or an electronic current limit. Servo peaks, fault survival and supply temperature remain unresolved.

The current live IPC read confirmed F4 pin2 on ARM_CONV_FUSED_POS and70um outer copper. KiCad returned AS_BUSY for MOD1/F5/K5/RSH2/J3 pad reads, so complete live path length and pad geometry were NOT established. Do not describe this proposal as a placement-bound or full-path validation. Saved geometry must not be silently substituted for current unsaved placement. If either path exceeds50mm, compact its placement or recalculate widths before completing it.

Return conductors require corresponding current capacity; the shared PACK_NEG trunk carries aggregate currents. Narrow pad entries, duplicate fuse pins, relay/shunt/terminal lands, zone necks and any via transitions require individual review. Coil/control/LED/Kelvin branches retain their separate lower-current treatment; these3/4mm values do not apply to converter internal switching traces or all PACK_NEG segments.

Only this analysis note was created. No native KiCad track, footprint, netclass or schematic changed. Mathematical checks passed both thermal and voltage-drop screens under the stated assumptions; no ERC/DRC, manufacturing release or hardware testing was performed.

Sources: [project original sizing method](../PCB_A_ROUTING_SIZE_SCREEN.md), [power budget](../PCB_A_DEVICE_POWER_BUDGET.md), [NVE primary conductor-sizing note](https://www.nve.com/Downloads/SB-00-083_Precision_High_Current_Sensing_Over_PCB_Traces.pdf). The original100mm10C widths of5.75mm input and7.50mm output remain historical screens and are not automatically changed in the project settings by this note.
