# USB protection revision — isolated proposal, 2026-10-13

## Decision

Recommend **one replacement control topology**: keep REF5025EIDR, replace the
TLV1821/Q6 analogue wired-OR with **TLV1812DR dual push-pull comparators** and
**SN74LVC1G97DBVR configured as a Schmitt-input AND**. Drive U9 EN positively
through100Ω, with **R16=33kΩ1%** EN pull-down (revised from100kΩ);
eliminate its raw5V pull-up. Take hysteresis from the stiff logic
output **before** that resistor. The original U9 power/current path, F8,
RSH4, service-OFF active-HIGH intent and automatic service release after STM
reset are unchanged in intent. U9 latched faults are not automatically cleared.

This is not integrated. Main Q6/R43/R44/R47/R48 and R45 remain unchanged.
The dated October12 proposal remains evidence, not the revision being edited.
There is **no guaranteed all-errors static or startup closure**: the new circuit
removes two important uncontrolled terms, but the remaining gaps below must
stay visible in the candidate. It is not a5.25V clamp, guaranteed6A assembly,
layout freeze, purchase instruction or fabrication approval.

## Current-source observations

Read the current converter README/native project, OV README/native schematic
and its fresh2026-10-13 XML, main Sheet06 and `main-after.xml`, and the dated
coordination/Q6 reports and helper. Current canonical converter is TPSM63610RDFR;
the old main Sheet06 i6A text is not proof that the separate candidate is i6A.
Main Q6 still has2N7002P metadata; R47/R48 values retain their0.1%-versus1%
procurement contradiction. Those old fields are not silently changed here.

Previous conditional model: reset margin7.321mV, released-EN margin21.463mV.
That model allocated comparator HiZ0.1nA, although the maker specifies it only
as typical. BSS138BK hot IDSS10µA was at VGS=0, not the nonzero reset gate;
its2.5V on-resistance was only a25°C bound. Substituting this topology removes
both those terms rather than assigning unsupported maxima.

## Frozen proposal connections and values

All returns below are quiet PCB-A PACK_NEG. No new PCB-B GPIO assignment,
firmware, motion interface or fifth converter signal is introduced.
References are functional names for the primary writer to allocate, not a
permission to overwrite existing references.

| Item | Exact connection/value |
| --- | --- |
| UREF | REF5025EIDR SOIC8;2VIN=fusedPACK,4GND,6VOUT=REF2V5;1EN open/default-enabled;3TEMP/5NR/7NC/8DNC unused as original candidate |
| UCMP | TLV1812DR SOIC8;8VDD=fusedPACK,4GND;1OUT1=OV_OK_HV,2IN1−=USB_SENSE,3IN1+=OV_REF;7OUT2=SERVICE_OK_HV,5IN2+=OFF_REF,6IN2−=OFF_SENSE |
| ULOGIC | SN74LVC1G97DBVR SOT23-6;5VCC=REF2V5,2GND,1In1=GND,3In0=OV_OK_LV,6In2=SERVICE_OK_LV,4Y=USB_ALLOW. With In1 LOW, truth table gives Y=In0 AND In2 |
| Sense | rawUSB5V→10k+1k series→USB_SENSE;USB_SENSE→10k→GND. Retain0.1%,5ppm/K precision contract |
| OV reference | REF2V5→499Ω→OV_REF;OV_REF→100k→GND;USB_ALLOW→1M→OV_REF. Each0.1%,≤25ppm/K;1M fits the maker family range, unlike a presumed single2.21M0805 |
| Level translation | Each comparator OUT→34.8k→corresponding LV logic input;each LV input→10k→GND. All1%,≤100ppm/K |
| OFF reference | REF2V5→10k→OFF_REF→10k→GND;both0.1%,≤25ppm/K |
| OFF request | existing3.3V OFF_REQ→4.7k→OFF_SENSE;OFF_SENSE→10k→GND;both1%,≤100ppm/K. No MOS gate remains |
| EN | USB_ALLOW→100Ω1%→U9 EN/UVLO;EN→R16=33k1%,≤100ppm/K→GND. **Remove** old raw5V→R43→EN and Q6 drain connection in eventual revision; old R44 is replaced by this33k return. Do not join push-pull outputs |
| Bypass | UREF VIN100nF50V and VOUT1µF25V as original;UCMP VDD100nF50V;ULOGIC VCC100nF25V. Effective capacitance, ESR, local placement and transient load remain qualification tasks |

The series4.7k OFF input, rather than1k, limits an unpowered-A/live-B input
upper-clamp current estimate to752µA. This is **not** isolation and does not
prove absence of backfeed. Retaining the original11k/10k sense impedance limits
gross-fault clamp current without appreciable threshold penalty.

[TI comparator RevE pinout/output and input-clamp requirements](https://www.ti.com/lit/ds/symlink/tlv1812.pdf),
[TI Schmitt gate RevN pinout/function](https://www.ti.com/lit/ds/symlink/sn74lvc1g97.pdf),
[TI E-grade reference RevO](https://www.ti.com/lit/ds/symlink/ref50.pdf).

## Static interval results

`python PCB/_usb_margin_20261013/protection_calc.py` prints JSON and writes
nothing. Independent deterministic endpoint enumeration, not simulation.
Preserved allocations: reference±0.08%; comparator±4.07mV and input bias±1.2nA;
sense resistors±0.15%; reference/hysteresis/OFF-divider resistors±0.35%.
General1%/100ppm resistors use±2% including the100K drift allocation.
Comparator push-pull drop bound0.25V is used for level translation; logic output
drop0.1V is used only after confirming its load remains below100µA.

| Quantity | Revised specified-envelope screen |
| --- | --- |
| Converter normal raw including allocated±15mV AC |4.967006–5.183738V |
| OV rising |5.202742–5.245109V |
| OV falling |5.200229–5.242619V |
| Minimum reset margin above normal peak | **16.492mV**, previously7.321mV |
| Normal peak to earliest trip |19.004mV |
| Latest static trip to5.25V |4.891mV; not dynamic headroom |
| Minimum same-corner hysteresis |2.374mV; noise/chatter testing remains necessary |
| EN HIGH |2.390450–2.494746V; minimum margin above U9 max1.23V=**1.160450V** |
| EN LOW |upper0.099719V; margin below U9 min shutdown0.54V=**440.281mV** |
| Logic output loading |source≤77.25µA/sink≤2.60µA, within100µA output bound |
| Exactly zero logic VCC |EN≤0.339966V from10µA output Ioff +0.1µA U9 leakage; complete-shutdown margin200.034mV |
| Comparator output loading |≤528.9µA at fusedPACK23V, below4mA bound |
| LV logic HIGH at PACK10V |minimum2.0711V |
| LV logic LOW |maximum0.09682V |
| LV input at PACK23V |maximum5.3345V; **23V is a bounded screen, not a TVS proof** |
| OFF_SENSE comparison threshold |1.24055–1.25945V |
| OFF_SENSE at assumed STM VOH2.735V |minimum1.83657V, OFF margin577.1mV |
| OFF_SENSE during HiZ with allocated10µA GPIO injection |≤0.10202V, release margin1.1385V |

No comparator output-HiZ or Q6 drain leakage enters the EN calculation now.
U9 EN leakage remains±0.1µA. Its series100Ω effect is explicitly included;
the small negative EN mathematical endpoint is not a claim of active negative
drive. A clamp/near-zero physical endpoint is expected.

For reproducibility, let a=1/R499+1/R100k+1/R1M and
OV_REF=(VREF/R499+USB_ALLOW/R1M+Iplus)/a. With
k=RsenseBottom/(RsenseTop+RsenseBottom), threshold is
(OV_REF+Voffset+Iminus×RsenseThevenin)/k. Rising uses USB_ALLOW=VREF−0.1..VREF,
falling uses0..0.1V. EN=(USB_ALLOW/Rseries+IU9)/(1/Rseries+1/Rpd).
Thus reference feedback no longer participates in a high-impedance EN solve.

## Guaranteed device data versus assumptions

Maker TLV1812 table5.7 gives full-temperature±4mV offset,±1.2nA bias,
0.25V output drops at4mA and10µA/channel maximum HIGH-state quiescent current.
However the offset test is VCM=VS/2 at12V. The100dB PSRR is typical and there
is no guaranteed CMRR maximum-error entry. The inherited±4.07mV aggregate
allocation is therefore **conditional**, not an all-common-mode/supply bound.
This issue also qualifies the older packet, not just this revision.

The gate specifies full-temperature0.1V drop at100µA and powered-off±10µA
Ioff. Its Schmitt thresholds are listed at2.3V and3V, not2.5V. The adjacent
maximum rising1.87V/minimum falling0.58V thresholds give healthy screening
margins201mV/483mV, but **interpolation is not a maker guarantee**. Confirm the
exact2.498–2.502V thresholds. Input-current±5µA endpoints are included in the
level model; supplier confirmation should cover the actual intermediate levels.

REF5025E output capability is±10mA; loaded accuracy is not automatically the
unloaded reference accuracy. OFF-divider current is about125µA, OV-reference
return about25µA, plus logic-output source current≤77.25µA with R16=33kΩ.
Their conservative combined maximum is about228µA, excluding logic ICC;
logic supply/current at intermediate LV input voltages is
not bounded by the rail-input10µA ICC table alone. A **1.2mA total external
reference-load allocation** is used, not a guaranteed logic ICC claim. The
known228µA load leaves about972µA for logic ICC inside this allocation; this
must be qualified, not assumed from the rail-input10µA row.
Enhanced-reference initial250ppm+165K×2.5ppm/K+normal14.7V line allowance+
1.2mA×35ppm/mA totals764.25ppm, within800ppm. At23V the same budget reaches
805.75ppm and exceeds it; do not extend threshold accuracy to that pack fault.
Comparator current comes from fusedPACK, not REF2V5. Check reference output
capacitance/stability and logic switching transient rather than assuming a DC
budget covers them. [REF50 enhanced-grade electrical table](https://www.ti.com/lit/ds/symlink/ref50.pdf).

Assume normal PCB-B VDD≥3.135V and a qualified push-pull GPIO≤4mA with
VOH≥VDD−0.4V. Actual pin/grade,3.3V supply, reset pull behavior and source/ground
drop remain PCB-B acceptance requirements. The10µA HiZ injection is an owner
allocation, not a newly discovered STM hot-pin guarantee. This comparator
interface no longer needs a2.5V MOS gate: minimum adequate GPIO VOH is about
1.88V for the static OFF threshold under the chosen divider, not a Vth inference.
OFF request HiZ/unpowered normally releases the service override **while
reference/comparator/logic supplies and input contracts are valid**.

## Remaining failure terms and smallest next action

1. **Finish one source-candidate review**, not main integration: independently
   verify pin graph, polarities, separate HV/LV outputs and the before-series
   hysteresis connection. Exact passive MPN selection is owned by the primary.
2. **Seek bounded supplier evidence**, or specify physical acceptance holds,
   for TLV1812 total offset at PACK10–14.7V/VCM≈2.49V, exact2.5V Schmitt
   thresholds/leakage/ICC, and reference load transient. An additional input
   error2.326mV approximately consumes the remaining4.891mV upper-trip margin.
   The helper explicitly screens an extra±1mV: upper margin falls to2.788mV,
   reset margin remains14.395mV. It does not invent a maximum for missing terms.
3. **Supply ramp/POR remains HOLD**: push-pull comparator POR holds outputs LOW
   while its supply initializes, but reference may ramp after the pack-powered
   comparators have initialized. Logic below1.65V is undefined while U9 can
   enable near1.23V. Schmitt action, a third AND input or an unqualified
   supervisor does not prove closure of this overlap. Loss/open reference or
   logic is not certified to force OFF or preserve ON. **Exactly-zero-VCC
   output leakage is now bounded below complete shutdown**: with maximum
   positive gate output Ioff10µA plus U9 EN leakage0.1µA, and R16 maximum
   33k×1.02=33,660Ω, EN≤10.1µA×33,660Ω=0.339966V, below0.54V by200.034mV.
   This conservatively ignores the parallel feedback return. The former100k
   value gives1.0302V with these same bounds, so this is a genuine improvement.
   It requires local logic VCC held at exactly0V and the stated device leakage
   conditions; an open reference, backpowered VCC or partial brownout is not
   the same condition. General power-loss/partial-ramp claims remain HOLD.
4. **Input-fault/power-domain checks**: when rawUSB becomes sufficiently high
   relative to PACK, the divided input exceeds TLV1812 VDD+0.2V. Higher divider
   impedance limits current but does not guarantee comparison while clamped.
   A live PCB-B OFF_REQ with PCB-A off can backfeed the comparator through its
   upper diode even with4.7k. Dedicated clamp/isolation would be another bounded
   revision if a qualified functional requirement demands it. No such circuit
   is silently assumed here.
5. **Supervised future electrical acceptance**, not performed here: sweep ramps
   and reset states, check hot/aged thresholds, local-ground shift, ripple,
   comparator chatter, raw fault slew plus disconnect delay/energy, and total
   loop voltage at load. Keep aging/solder shift/reference thermal hysteresis,
   ground offsets and unallocated drift separate. The15mV AC envelope and
   ≤35mΩ6A loop target remain assumptions; nothing in this control revision
   closes module/copper/harness thermal limits or U9's3A-to6A resistance gap.

## Part evidence and bounded rejected screens

Exact India listings inspected2026-10-13: [TLV1812DR Mouser India](https://www.mouser.in/en/ProductDetail/Texas-Instruments/TLV1812DR?qs=IPgv5n7u5QamOoa0nQffjw%3D%3D)
indexed11,958 available, MOQ1,₹127.66; [SN74LVC1G97DBVR Mouser India](https://www.mouser.in/ProductDetail/Texas-Instruments/SN74LVC1G97DBVR?qs=nqigI8dpoHK0Hd%2FJSa%2FqPA%3D%3D)
indexed25,386,MOQ1,₹21.43. These are exact-SKU catalog observations, not live
inventory reservation, landed price or guaranteed Indian delivery. No login,
cart, contact or purchase. Reference is the already selected exact E-grade SKU.

Finite alternate checks: LM393B/LM2903B hot VOL maximum0.55V is above U9's0.54V
complete-shutdown requirement; TLV1702 full-temperature offset±5.5mV and
output-low specifications do not improve this budget. TLV9022/9032 still lack
maximum input-bias data; low-voltage supply also complicates gross-fault input
range. Neither typical leakage nor typical PSRR was promoted to a bound.
[TI LM393 family RevAH](https://www.ti.com/lit/ds/symlink/lm393.pdf),
[TI TLV1702 RevD](https://www.ti.com/lit/ds/symlink/tlv1702.pdf),
[TI TLV902x/903x RevH](https://www.ti.com/lit/ds/symlink/tlv9022.pdf).

## Checks and ownership

Electrical-role contract fallback actually loaded; AMR required context,
electrical skill and full readability reference, shared brief/protocol and own
handoff refreshed. Source snapshot validation **FAIL** because recorded role
snapshots are stale; inspected current task sources and did not rebaseline.
Scoped status preserved others' untracked work. Only this report and helper
were written with apply_patch. Calculation and assertions **PASS**, JSON stdout
only. Native/ERC/DRC/simulation/hardware tests were not run by this worker;
primary owns the separate candidate and those checks. No readiness claim.
