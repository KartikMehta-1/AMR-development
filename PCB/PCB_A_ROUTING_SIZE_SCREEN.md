# PCB-A preliminary copper sizing

2026-10-20. Completed analytical comparison; NOT final routing rules or a current rating.
No KiCad file, placement, outline or netclass was changed by this activity.

## Recommendation and understanding

Use four layers; request a quote/DFM check for minimum **70 um finished outer
copper and 35 um inner copper**, nominal 1.6 mm board. This is a proposed
2/1/1/2 oz stack, not a supplier-confirmed construction. Keep In1 a substantially
continuous common return plane; In2 can distribute power/low-speed signals only
where return continuity and capacity permit. Do not count either inner layer as
free extra current capacity. Preserve outer-layer heavy power corridors and
short converter loops. Do not split ground simply by functional block.

The previous 0.20 mm power widths remain placeholders. The results below size
an illustrative 100 mm conductor; they are not instructions to draw every
branch this wide regardless of length. Repack the 240 x 180 mm staging board
inside the agreed <=200 x 200 mm assembly envelope, allowing vendor-required
rails/handling, before measuring actual paths and applying final dimensions.

## Inputs and method

- Existing device budget and routing register supply allowances, not measurements.
- Local electronics air 60 C; permitted copper rise 10 C; resistance at 70 C.
- Copper resistivity 1.724e-8 ohm m at 20 C, coefficient 0.00393/K.
- Compare minimum finished thicknesses 35 and 70 um. Actual procurement must
  specify guaranteed finished copper, not confuse starting foil with plating.
- Assumed conductor length 100 mm for each row, not measured geometry.
- Drop limits: battery/control positive conductor 50 mV; regulated positive
  conductor 25 mV; 3.3 V conductor 15 mV. Return conductor needs a separate equal
  budget at its own aggregate current. These are board-copper allocations only:
  contacts, relays, fuses, shunts, protection ICs and harness drop are additional.
- Thermal screen: legacy IPC-2221 external chart fit
  `I = 0.048 * rise^0.44 * area_mil2^0.725`.
  This is NOT an IPC-2152 model or board-specific simulation; heat from adjacent
  converters and enclosure airflow are not represented. Wide-plane/high-current
  extrapolations, particularly the main trunk, are not validated by the formula.
- DC screen: `R = rho * length / (width * thickness)` and `drop = I * R`.
- Nominal proposed width is max(thermal width, DC width, 0.20 mm) / 0.8,
  rounded upward to 0.25 mm. The 0.8 factor screens the vendor's published
  +/-20% trace-width tolerance. It is not a guarantee about finished copper
  thickness or local pad etching. No layer-sharing credit is taken.

## Calculated nominal corridors

All widths in mm, for ONE external conductor. Main/drive and input-fuse cases
are stress screens, not validated load currents or fuse let-through coverage.

| Path | Screening A | 35 um / 1 oz | 70 um / 2 oz |
| --- | ---: | ---: | ---: |
| Main trunk stress case | 30 | 44.25 | 22.25 |
| Drive stress case | 15 | 22.25 | 11.25 |
| Arm converter input stress case | 7.5 | 11.25 | 5.75 |
| Arm 7.5 V output ceiling | 5 | 14.75 | 7.50 |
| Orin input reserve, 90 W / (85% x 11 V) | 9.626 | 14.25 | 7.25 |
| Orin output reserve, 90 W / 11.52 V | 7.813 | 23.25 | 11.75 |
| USB input, 40 W / (85% x 11 V) | 4.278 | 6.50 | 3.25 |
| USB raw converter output reserve | 8 | 23.75 | 12.00 |
| USB protected output, nominal limit ONLY | 6 | 17.75 | 9.00 |
| Logic input, 10 W / (80% x 11 V) | 1.136 | 1.75 | 1.00 |
| Logic 5 V stage goal | 2 | 6.00 | 3.00 |
| PCB-B protected feed screening case | 1.5 | 4.50 | 2.25 |
| Panel protected feed screening case | 1 | 3.00 | 1.50 |
| Monitor 3.3 V reserve | 0.1 | 0.50 | 0.25 |
| Safety/control stress case | 2 | 3.00 | 1.50 |

For these assumptions DC drop governs every row; the 30 A thermal result is
outside a credible narrow-trace application and must not be promoted to a
plane rating. At 30 A the 70 um/22.25 mm corridor has approximately 49.7 mV
drop and 1.49 W loss per 100 mm at the assumed minimum etched width. Return
adds its own loss. This argues for shortening the trunk, not casually accepting
a long hot corridor. A shared return needs segment-by-segment summed current.

The 90 W Orin case is a transient design reserve conservatively screened as
continuous here; it does not prove that MOD2 can supply it at 60 C. The existing
63 W allocation needs 5.469 A at 11.52 V. The exact carrier/hot qualification
still matters. The illustrative 11 V input is NOT a selected cutoff.
USB 8 A reserve is upstream of U9; it does not authorize an 8 A protected hub.
The nominal 6 A row must be recalculated for U9's upper current-limit tolerance
and timed fault response. PCB-B/panel 1.5/1 A rows are selected screening
envelopes, not assertions about their installed upper trip limits.

For a shorter route recompute both terms, not simply scale the final number.
Example: USB raw 8 A at 70 um, length 25 mm -> DC width 2.357 mm versus thermal
2.644 mm; after width tolerance and rounding, 3.50 mm rather than 12 mm.
This is why compact placement is valuable. IC pad escapes and switching nodes
require specific short-neck and layout checks, not uniform wide SW copper.

## Signals, return and vias

- Ordinary low-speed control and Kelvin/sense traces: propose 0.25 mm width,
  0.20 mm clearance. Fine-pitch pad escapes require local DFM checks. Sense
  pairs need quiet routing; wider copper is not a substitute for Kelvin origin.
- Power clearance: propose >=0.25 mm where available, retaining documented
  package-pad constraints. This is not an insulation/compliance certification.
- Keep existing 0.60/0.30 mm via/drill as a candidate for signals only. Vendor
  tool-diameter annular-ring rules need allowance for plating/tool selection;
  0.30 mm finished hole is not necessarily a 0.30 mm drill tool.
- Prefer same-layer heavy paths. Power-transition candidate: 0.80 mm pad with
  0.30 mm finished hole, subject to vendor drill/tool confirmation. Do not put
  open vias in solder paste lands without an accepted assembly treatment.
- A 1.6 mm long, 0.30 mm finished-hole barrel with 20 um copper screens at
  1.641 mOhm at 70 C: 1.64 mV and 1.64 mW at 1 A. This is DC evidence only,
  NOT a 1 A via thermal rating. Via counts and sharing remain unresolved until
  connection geometry, plating and thermal analysis are available. No approved
  via array count is asserted. Module thermal-via arrays follow maker layout.

## Remaining gates and next step

1. Request vendor confirmation of minimum finished 70/35/35/70 um stackup,
   fine-pitch mask/paste compatibility, finished-hole/tool conventions and panel
   handling within the assembly envelope. Do not order anything yet.
2. Repack while preserving short converter input/return loops and reserve the
   calculated power corridors. Measure actual lengths and return bottlenecks.
3. Recalculate each segment and short pad neck, including connector/shunt/fuse/
   relay/IC losses. Check aggregate return, upper trip tolerances, startup and
   fuse I-squared-t fault survival. Do not equate fuse values with copper rating.
4. Review supplier stackup and geometry, then persist accepted netclass widths,
   size palette, zone constraints and via arrays. Keep UNSIZED until this gate.
5. Route converter loops, power and return, then quiet sensing and controls;
   run native DRC/visual/persistence checks. Final prototype needs supervised
   thermal/drop/load qualification; no hardware readiness is claimed here.

## Reproduction and sources

`node PCB/calculate-routing-sizes.cjs` prints thermal/DC/nominal dimensions
and asserts numerical reference cases and selected-width drop/thermal bounds.
Initial test reference was corrected from 0.771 to 0.78144 mm for 2 A/35 um;
the final run passes. No native CAD validation was needed for document-only work.

Primary sources checked 2026-10-20:

- [PCB Power rigid capabilities](https://www.pcbpower.com/technology/technical-capabilities-rigid-pcb):
  copper options, starting-foil minimum geometries, width tolerance, hole plating.
- [PCB Power assembly capabilities](https://www.pcbpower.com/technology/technical-capabilities-pcba):
  fine-pitch board envelope. Actual project service acceptance is still pending.
- [NVE high-current PCB conductor application note](https://www.nve.com/Downloads/SB-00-083_Precision_High_Current_Sensing_Over_PCB_Traces.pdf):
  empirical IPC-2221 current/rise relation and thermal-model limitations.

Project inputs: PCB_A_ROUTING_CONSTRAINTS.md, PCB_A_DEVICE_POWER_BUDGET.md,
and current converter reference README files. No battery BMS rating, measured
motor peaks, protection upper thresholds or hot converter capability is invented.
