# PCB-A relay and coil-driver selection review

Date: 2026-10-09. Status: first selection pass complete; conditional engineering
shortlist only. Not a purchasing BOM, physical-part freeze or safety approval.

## Decision and scope

**Current selection update,2026-10-10:** user approved two separate CP1a-12V /
ACP331 relays for K3/K5, replacing the K5 CPH shortlist. Use the
[common relay update](PCB_A_COMMON_RELAY_UPDATE.md) for current four-leg maps,
coil/F9 calculations and qualification holds. The mixed CP/CPH budgets and
unresolved Form-A statements below are historical; exact maps were subsequently
closed. Subsequent native integration2026-10-10 replaces each K/L pair with one
four-pin A/B-unit relay; footprints remain blank.192 components/135 named nets/
ERC0; normalized connectivity preserved and changed-sheet visual review done.
[Current switching/suppression review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md)
records the Panasonic >=24V suppression recommendation gap in the SMAJ18CA
shortlist and remaining duty/energy/release holds. Historical source statements
below describe the earlier pass; no hardware release is made.

**Later 2026-10-09 battery continuation supersedes the R1/D3 HOLD below:**
native R1 changed 100 ohm ->4.7k after independent bounded review and verified
backup. R2/D3 and all nets preserved. At provisional 14.7 V and R1 minimum
4653 ohm, any passive DC clamp dissipates <=11.61 mW; R1 even with a gate short
dissipates <=46.44 mW. This bounds normal-static heating without assuming a
precise low-current zener voltage. Exact part, transient/leakage, switching and
panel minimum-load qualification remain open. D3 BZT52H-C12,115 is now a
conditional candidate, not an assigned purchasing part. The historical
14.6 V/100-ohm figures below describe the earlier pass, not current R1.
At 14.7 V the mixed nominal coils screen 3.734 W, or3.759 W with three ideal
clamp feeds before other loads; the aggregate5 W allowance remains unqualified.
See [battery power-path review](PCB_A_BATTERY_POWER_PATH_REVIEW.md) and its
final audit. The later change does not select or substitute any relay.

Retain the existing PCB-A/B/C architecture and battery-fed relay coils. This
original shortlist used K1 CB, K3 CP and K5 CPH; current K5 is CP as noted above.
K5 remains especially conditional because its actual 7.5 V servo-load duty is
not established by the published 14 V tests. No native KiCad parts, values,
footprints, wiring or notes were changed in this pass.

An electrical specialist researched candidates; an independent safety specialist
reviewed load interruption, suppression and restart limitations. The coordinator
verified current connectivity, reviewed manufacturer drawings and owns these
document updates. The electrical-design skill kept logical connectivity separate
from physical-pad qualification; the safety-review skill kept emergency contact
stress and motion permission separate from ordinary relay/current ratings.

## 1. Relay shortlist

Quantity is one per position if subsequently qualified. These are unsuppressed,
sealed PCB-mount, normally-open candidates; do not substitute versions containing
an internal diode without reviewing release behavior.

| Position / role | Exact candidate / manufacturer code | Contact evidence | Coil evidence at 12 V / 20 C | Remaining qualification |
| --- | --- | --- | --- | --- |
| K1 master battery-bus switching | Panasonic CB1a-T-P-12V / ACB36101 | 40 A at 14 VDC resistive | 103 ohm +/-10%; approximately 117 mA / 1.4 W; published usable 10-16 V range | All converter-input inrush; actual DC make/break and fault duty; full-charge/transient and hot/cold limits |
| K3 MDD20A supply switching | Panasonic CP1a-12V / ACP331 | 20 A at 14 VDC resistive; manufacturer also publishes specific motor-life cases | 225 ohm +/-10%; approximately 53 mA / 0.64 W; published usable 10-16 V range | MDD20A input capacitance, simultaneous drive demand, regeneration and loaded emergency interruption |
| K5 7.5 V SO-101 supply switching | Panasonic CP1aH-12V / ACPP341 | 20 A at 14 VDC resistive; specific capacitive endurance case | 320 ohm +/-10%; approximately 37.5 mA / 0.45 W; usable 10-16 V at 85 C | Actual 7.5 V minimum-load reliability, inrush, loaded interruption and possible backfeed |

Sources: [CB October 2024 catalog, printed pp2-4 and p7 drawing](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf),
[exact CP1a manufacturer specification](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v),
[CPH September 2024 catalog, printed pp2-4](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cpp.pdf).
The latter is the **power-type CPH** catalog, not the standard CP catalog;
standard CP specifications above come from its exact manufacturer model page.

The reference minimum switching load is 1 A at 14 VDC. It is not proof of
reliable switching at 7.5 V or at a small standby load. Qualify the actual duty
or obtain manufacturer application confirmation; do not interpret a minimum
switching-load figure as a required continuous holding current.

K3's standard CP has published motor tests including 25 A inrush / 5 A steady
at 14 V. CPH has a 60 A inrush / 1 A steady capacitive endurance case. Neither
is an unrestricted peak rating or a qualification of the MDD20A supply input.
CPH remains an alternative K3 candidate if charging input capacitors dominates;
actual waveforms decide, not a preference for the largest headline number.

The 14 V resistive ratings do not by themselves qualify interruption at the
provisional 14.6 V pack maximum, particularly with regeneration or capacitance.
Published unsuppressed release limits must not be reused for the installed
suppressed circuits without evidence.

### Alternatives screened out as direct-battery replacements

- Panasonic JW1aFSN-DC12V-F / AJW2211F has useful low-load/DC specifications,
  but the current July 2026 catalog recommends coil voltage within +/-5% of
  nominal: 11.4-12.6 V. Direct 12.8/14.6 V battery operation is outside that
  recommendation. A maximum allowable value is not the recommended operating
  window. No regulated coil rail is silently added. [Current JW catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/power/catalog/mech_eng_jw.pdf)
- TE T9AS1L12-12 has a 155-ohm / 0.9 W coil. At 14.6 V the nominal-resistance
  screen is 1.375 W, above the current datasheet's 110% maximum-coil-power
  figure of 0.99 W. Its headline contact rating also does not establish our
  DC duty. [Exact TE model and datasheet access](https://www.te.com/en/product-2-1393210-4.html)
- The narrow Omron G5Q check did not establish a better drop-in: standard/EU
  versions are 5 A at 30 VDC, while higher-inrush examples are AC duties.
  Coil maximum figures cannot replace the specified rated-voltage performance
  conditions. [July 2025 G5Q catalog](https://components.omron.com/system/files/2025-07/datasheet_pdf/J155-E1.pdf)

No verified alternative was found in this bounded search that closes K5's
low-load, DC interruption and battery-fed-coil requirements simultaneously.

## 2. Coil budget and supply-window screening

The repository's probable battery is a 4S LiFePO4 pack, nominal 12.8 V and
approximately 14.6 V full charge. Its physical BMS/current limits and minimum
loaded operating voltage remain unconfirmed. The budget's illustrative 11 V
is **not** a selected cutoff. See `docs/hardware/Component_specifications.md`
and [device power budget](PCB_A_DEVICE_POWER_BUDGET.md).

At 14.6 V, use I=V/R and P=V^2/R with nominal 20 C coil resistance:

| Candidate | Current | Coil power | Coil power at resistance -10% |
| --- | ---: | ---: | ---: |
| K1 CB | 141.75 mA | 2.070 W | 2.299 W |
| K3 CP | 64.89 mA | 0.947 W | 1.053 W |
| K5 CPH | 45.63 mA | 0.666 W | 0.740 W |
| Total | 252.26 mA | 3.683 W | 4.092 W |

Three CB coils would instead consume 6.209 W before any control electronics.
The working mixed shortlist therefore improves the screen without establishing
that the previous aggregate 5 W safety/control allowance is sufficient.

Current branch separation, including ideal 12 V gate clamps:

- F2: K1 coil 2.070 W plus existing R1/D3/R2 gate input 0.380 W = 2.449 W.
- F9: K3/K5 coils 1.614 W plus both enabled gate inputs approximately 0.016 W
  = 1.630 W, **before** battery-fed LEDs/other branch circuitry.
- Combined coils and three gate inputs: approximately 4.079 W before those
  other loads, at nominal resistance and the ideal clamp assumption only.

For illustration, copper coefficient 0.00393/C, -40 C initial coil temperature
and -10% resistance produce approximately 5.355 W for the three coils alone.
This is not a measured value, a guaranteed manufacturer model, or a declared
robot ambient requirement. Actual minimum/maximum enclosure temperatures must
be defined before choosing design corners. Coil heating and supply drops affect
pickup/holding; the 20 C pickup specification is not the hot-start guarantee.

Check voltage **at each coil** after its fuse, PCB/harness, mushroom NC contact
where applicable, and MOSFET drops. K1 uses the main-control path, not the
emergency NC loop. Full charge fits the nominal candidate coil windows, but a
pack near 10 V may not leave a guaranteed 10 V at the coils. F2/F9 selection
also needs the final current budget and fault-coordination evidence, not these
power totals alone.

## 3. Driver and suppression shortlist

| References | Working choice / requirement | Status |
| --- | --- | --- |
| Q1/Q2/Q4 | Retain onsemi NVRGS055N06CLT1G, 60 V N-channel MOSFET, SOT-23 | Current symbol G1/S2/D3 mapping agrees with maker; transient/thermal qualification remains open |
| D1 | Vishay SS16-E3/61T, 1 A / 60 V, SMA DO-214AC, ordinary flyback | Conditional replacement candidate only; polarity and main-relay release/life must be checked |
| D4/D7 | Littelfuse SMAJ18CA, bidirectional 18 V TVS, SMA DO-214AC | Conditional candidate; coil energy, repetition, temperature, release time and NC contact stress unresolved |
| D5/D8 | Nexperia BZT52H-C12,115, 12 V, SOD123F | Conditional low-current gate-clamp candidate; low-current/transient behavior remains to verify |
| D3 | Higher-dissipation 12 V clamp or a separately reviewed gate-feed revision | HOLD: do not copy the small D5/D8 clamp onto the 100-ohm R1 main-gate circuit |
| R1 | Existing 100 ohm; require tolerance/voltage/thermal evidence and suitable power rating | Nominal full-charge screen 67.6 mW; package and worst-case rating not frozen |
| R5/R12 | Existing 4.7k; include persistent inhibit state in rating check | With gate pulled LOW, each dissipates approximately 45.4 mW at 14.6 V |
| R2/R6/R13 | Existing 100k gate pull-downs | Preserve values; select physical parts after tolerance/voltage/ambient check |

[onsemi MOSFET datasheet](https://www.onsemi.com/download/data-sheet/pdf/nvrgs055n06cl-d.pdf)
specifies 51 milliohm maximum at 10 V gate and 70 milliohm at 4.5 V under its
test conditions. Coil conduction loss is small at the screened currents;
inductive turn-off voltage, not the headline drain-current number, is the
important remaining check. No 5.11 A PCB rating is inferred.
[Vishay SS16 datasheet](https://www.vishay.com/docs/88746/ss12.pdf) gives the
exact order code and package. Do not replace D4/D7 with ordinary diodes merely
because D1 uses one: suppression affects the release speed.

For [Littelfuse SMAJ18CA](https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d),
the table gives 18 V standoff and 29.2 V maximum clamp at the specified
13.7 A pulse. The rough MOSFET screen is 14.6+29.2=43.8 V versus 60 V.
This is **not** a temperature-qualified transient bound at actual coil current.
Resolve E=0.5*L*I^2, waveform/repetition, tolerance, hot clamp and harness
overshoot using actual relay data. A 400 W pulse headline is not continuous
power or proof of repetitive suitability.

### D3 thermal finding

With 14.6 V input, R1=100 ohm, R2=100k and ideal 12 V clamp:
R1 current is 26 mA, R2 current is 0.12 mA, and D3 dissipates approximately
0.311 W. Battery input to this gate network is approximately 0.380 W.

[BZT52H data, Rev7](https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf)
permit 375 mW at 25 C on the standard footprint; 830 mW requires a specified
1 cm^2 cathode copper pad. With its standard-footprint 330 K/W thermal figure,
the nominal screen gives approximately 102 C rise; enclosed/hot operation and
tolerance leave inadequate unqualified margin. D5/D8 screens are only about
5.2 mW each, but operate below the 5 mA zener-voltage test current.

For D3, a larger 12 V device such as a BZX85C12 is an investigation candidate,
not a completed fix: [Vishay BZX85 datasheet](https://www.vishay.com/docs/85607/bzx85.pdf)
conditions its headline power/thermal figures on controlled lead temperature
and specified pulse duration. Alternatively review raising R1 and recalculate
gate bias/turn-off/transients. **Neither part nor resistor value was substituted**;
do not release a generic unqualified 12 V zener into manufacturing.

### India sourcing follow-up (2026-10-09)

[Selection register](PCB_A_INDIA_PARTS_SELECTION.md#2-relays-map-and-purchase-channel-shortlist)
adds exact India-facing purchase leads and Form-A CAD closure routes. K1's
30/87/85/86 map is confirmed; standard CP and CPH exact Form-A footprint
geometry remain held. Do not copy the CPH pattern for standard CP. ACPP341
single-piece sourcing is not established; common CP1a-12V for K5 is a proposed
alternative requiring coil-budget/suppression/load review, not an adopted
replacement. Native K/L representation, coil candidates and power behavior
are unchanged by this research. Use the subsequent battery review for current
R1=4.7k and14.7 V static screens rather than this earlier100-ohm finding.

## 4. Physical relay representation and pin mapping

Current K1/K3/K5 are two-pin conceptual contacts; L1/L2/L3 are conceptual coils
excluded from BOM and PCB. Assigning a physical relay footprint to K alone
would omit coil pads. Replace each pair with **one physical relay reference**,
optionally separate schematic units sharing that reference. There must be three
physical relay BOM entries, not three switches plus three purchased inductors.

Preserve these actual saved-source logical nets (qualified root prefixes are
shown in `_relay_selection_20261009/current.xml`):

| Physical relay | COM: old contact pin 1 | NO: old contact pin 2 | Coil positive: old L pin 1 | Coil low: old L pin 2 |
| --- | --- | --- | --- | --- |
| K1, incorporating L1 | PACK_FUSED_POS | MASTER_CONTACT_OUT_POS | MAIN_CTRL_FUSED_POS | K1_COIL_LOW |
| K3, incorporating L2 | DRIVE_FUSED_POS | DRIVE_SW_POS | DRIVE_ESTOP_OK_POS | K3_COIL_LOW |
| K5, incorporating L3 | ARM_7V5_UNSW_POS | ARM_RELAY_OUT_POS | ARM_ESTOP_OK_POS | K5_COIL_LOW |

- The CB PCB drawing genuinely labels 30 COM, 87 NO and 85/86 coil.
  For an unsuppressed coil, a documented positive=86 / low=85 convention can
  be used after exact order-code/drawing verification. Verify bottom-view
  mirroring before creating the top-view footprint.
- The shared CPH drawing labels functions, **not** automotive numeric pads.
  It shows four rounded slots plus two round coil holes; two NO legs are
  internally connected. Thus a naive four-pad SPST footprint is unsuitable.
  The shared Form C drawing does not establish whether the selected Form A
  physically omits the NC leg or retains an unused leg. Exact-part CAD/drawing
  or manufacturer confirmation is still required. All active load legs must
  be mapped and connected, with explicit handling of any unused leg.
- CP/CPH body envelope is approximately 14 x 13 x 9.5 mm above the seating
  plane; the approximately 13.5 mm figure includes 4 mm lead projection.
  Exact selected-package/mechanical confirmation remains required.

No new relay symbol, footprint assignment or physical pin-map freeze occurred.
After qualification, native substitution needs closed editor/no lock, fresh
verified backup, pin-by-pin mapping, approved behavior preservation, root/child
netlist and ERC comparison, BOM review and fresh visual review of changed pages.

## 5. Emergency-path and failure limitations

- Qualify both turn-off paths: Q2/Q4 pulling coil low-side OFF with supply
  present, and the mushroom NC opening its coil-positive feed. The latter
  allows the coil supply node to swing negative; the opening NC may see
  battery voltage **plus inductive suppression voltage**, not only 14.6 V.
  Select actual DC inductive contact duty/life and release-time criteria
  together with D4/D7. [TE relay suppression guidance](https://www.te.com/en/products/relays-and-contactors/electromechanical-relays/intersection/relay-coil-suppression-dc-relays.html)
- D4/D7 suppress coil energy only. D2 sits on PACK_FUSED_POS and is isolated
  from the drive rail when K3 opens. Neither closes the motor-regeneration or
  downstream-energy problem. Obtain MDD20A/load and BMS charge/disconnect
  evidence before deciding whether additional protection/precharge is required.
  K2/RPRE1 remain DNP; no dump circuit or new coil rail is implicitly approved.
- A welded K3/K5 contact can retain actuator power even after the NC coil
  loop opens. Auxiliary status is cable/status evidence, not proof the power
  contacts opened or a certified redundant stop.
- Q3/Q5 inhibit defaults LOW. STM reset/loss does not by itself remove actuator
  power. Preserve the approved power-restoration behavior after mushroom
  release while requiring fresh UI motion permission through STM for drive
  and Orin for arm. That software implementation is still deferred; this
  selection review does not grant motion readiness.

## 6. Completed checks and smallest remaining gates

Source-only checks for this pass:

- Fresh complete-root KiCad netlist/ERC: PASS, 195 components / 135 named nets /
  zero ERC violations. Component attributes and exact named pin memberships
  match the dated `PCB/_layout_ready_20261008/final.xml` checkpoint.
- Native source hash stability during the fresh audit: PASS. Current saved
  bytes are recorded in `_relay_selection_20261009/audit.json`; equality of
  connectivity does not imply equality to an old visual rendering.
- Manufacturer CB and CPH terminal drawings: inspected by primary and
  electrical specialist. CPH Form A leg count/pad assignment remains open.
- Whole-schematic fresh visual review: NOT VERIFIED in this bounded pass.
  No schematic edit was made; no visual pass is inferred from ERC.
- Context-memory validator: FAIL from existing stale recorded snapshots.
  Current source/context was read; stored hashes were not rewritten.
- Simulation, bench testing and robot hardware validation: NOT RUN.

Evidence and rerun: `PCB/_relay_selection_20261009/audit_relay_selection.py`,
`current.xml`, `current-erc.json`, `audit.json`, downloaded `cb.pdf`, `cp.pdf`
(CPH power catalog), `jw.pdf` and the rendered manufacturer drawing pages.
Helper syntax, focused whitespace, source-only harness validation (16 scenarios)
and static contract checks: PASS. Independent bounded report review found no
material safety correction; its minor K1/NC wording refinement was applied.
Exact commands/results are in the task packet. No software-only check qualifies
hardware.

Before native substitution/final selection, obtain:

1. Battery/BMS label and loaded minimum/maximum voltage; enclosure temperature
   range. Recalculate coil/gate and F2/F9 budgets at defined corners.
2. Load capacitance/inrush, steady/interrupt current and regenerative/backfeed
   envelope for K1/K3/K5; manufacturer confirmation or suitable actual-load
   qualification, including low-load switching at 7.5 V.
3. Exact Form A terminal drawing/CAD; D3 thermal solution and D4/D7 energy/
   clamp/release checks; actual mushroom DC inductive contact rating.

Do not deliberately stall motors/servos to collect these values. Any powered
measurement or relay/emergency test needs a separately authorized supervised
procedure, safe arm support, current limiting and defined acceptance criteria.

Then serialize the physical relay edits and independently review their pads,
connectivity, BOM and visual presentation. In parallel, the next source-only
work item is exact retained converter, Orin-carrier and powered-hub identity
closure (A04); it does not require prematurely freezing these relay candidates.
