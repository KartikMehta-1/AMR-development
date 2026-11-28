# PCB-A relay switching-duty and suppression review

## Current component checkpoint: 2026-10-10

The dated integration baseline below is retained as evidence. A subsequent
native batch selected D1 SS16, D4/D7 SMAJ24CA, Q2/Q4 100 V PMV280ENEA and
0.75 W high-power R1/R5/R12, and assigned ACP331 draft footprints to K3/K5.
The current source has 194 components / 137 nets / zero ERC findings. Existing
hardwired coil paths are preserved. See [component closure](PCB_A_COMPONENT_CLOSURE.md)
for exact selections and remaining thermal, release-time, contact-duty and
physical-mounting holds. K1's footprint is still unfinished; source checks do
not demonstrate safe interruption of motor or converter current.

Reviewed 2026-10-10. Source-only engineering checks completed; physical duty,
release time and suppression qualification remain HOLD. No energized test,
motion, purchasing or fabrication release. Retain the approved architecture.

## Outcome

- Logical integration PASS: K1, K3 and K5 each have one four-pin, two-unit
  symbol, A contact / B coil. Separate L1/L2/L3 representations are retired;
  there are three relay BOM entries, not six parts. Footprints remain blank.
- Connectivity PASS: all 135 named nets and every normalized pin membership
  preserved; 195 old components become 192 by merging the three coil entries.
  Root ERC remains zero. Pin endpoints, nonrelay components, hierarchy,
  wires and labels are unchanged. Only native Sheets 01/03/04 and the custom
  symbol library changed; ten other native files remain byte-identical.
- Changed-page readability inspected at full-page and close-view scales;
  this does not certify unchanged pages or physical safety. Source evidence:
  `_relay_integration_20261010/verification.json` and fresh `after.pdf`.
- Focused independent review PASS for logical pin mapping/BOM, source identity,
  cached-library consistency and changed-item readability; no material actionable
  defect. This does not close the physical holds below.
- D1 flyback polarity and D4/D7 bidirectional topology PASS source inspection.
  Their actual pulse energy, repetition, hot behavior and release time are
  NOT qualified. Exact native diode/TVS values remain TBD, not assigned parts.
- Important finding: the earlier SMAJ18CA candidate does not establish the
  relay maker's recommended >=24 V zener suppression for 12 V coils. Do not
  freeze it or silently substitute a higher clamp; recheck the entire circuit.

## 1. Relay contact duty

| Reference / selected candidate | Published reference duty | AMR-specific gap / decision |
| --- | --- | --- |
| K1 CB1a-T-P-12V / ACB36101, conditional | 40 A at 14 V DC resistive; minimum load 1 A at 14 V / 20 C; unsuppressed release <=15 ms at rated coil voltage / 20 C, excluding bounce | K1 closes onto converter and driver input capacitance. Actual make/break current, inrush, 14.7 V duty and suppressed release/life remain HOLD. |
| K3 CP1a-12V / ACP331, approved design selection | 20 A at 14 V DC resistive, 100,000 operations at 1 s ON / 9 s OFF; specific direct-motor example 25 A inrush / 5 A steady at 14 V, 200,000 operations | The MDD20A supply input is not the maker's direct-motor test circuit. Input capacitance, regeneration, actual interruption and endurance remain HOLD. |
| K5 CP1a-12V / ACP331, separate approved relay | Same CP reference duties; minimum load 1 A at 14 V / 20 C; unsuppressed release <=10 ms, excluding bounce | A 7.5 V SO-101 supply with variable standby/load is not established by those 14 V tests. Low-load contact reliability, startup, servo backfeed and loaded opening remain HOLD. |

Published carrying current, fuse nominal current and initial switching curves
do not establish make/break endurance, fault interruption or welded-contact
avoidance. Obtain actual-load evidence or maker application confirmation.

Sources: [exact CB specifications](https://industry.panasonic.com/global/en/products/control/relay/vehicle/number/acb36101),
[CP specifications](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v),
[CP catalog ASCTB225E202409, printed p3](https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf).

## 2. Coil and driver reference calculations

Use I=V/R and P=V^2/R at fixed 20 C resistance. 14.7 V is a provisional
normal CV-upper scenario, NOT a confirmed transient ceiling or BMS limit.

| Coil | R at 20 C | At 14.7 V, nominal R | At 14.7 V, R minus 10% |
| --- | ---: | ---: | ---: |
| K1 CB | 103 ohm | 142.718 mA / 2.0980 W | 158.576 mA / 2.3311 W |
| Each K3/K5 CP | 225 ohm | 65.333 mA / 0.9604 W | 72.593 mA / 1.0671 W |
| All three | -- | 273.385 mA / 4.0188 W | 303.761 mA / 4.4653 W |

F9 supplies only the two CP coils: 145.185 mA / 2.1342 W at minus 10% R.
K1 is on F2. Gate feeds, indicators and status circuits are additional loads;
the old aggregate 5 W allowance and F2/F9 ratings are not qualified by this.

NVRGS055N06CL: native G1/S2/D3 agrees with maker. VDS rating 60 V, VGS +/-20 V.
Using maximum 70 milliohm at VGS=4.5 V / 25 C gives reference conduction losses
1.76 mW for K1 and 0.369 mW per CP at the above currents. These are NOT
hot-start, switching or thermal guarantees. No usable avalanche-energy rating
was established; do not rely on uncontrolled MOSFET avalanche.
[onsemi datasheet, Rev1 April2023](https://www.onsemi.com/download/data-sheet/pdf/nvrgs055n06cl-d.pdf).

Actual minimum loaded coil voltage, winding temperature and cold/hot corners
are missing. Panasonic describes approximately 0.4%/C copper resistance change
and requires actual enclosure/hot-restart consideration; room-temperature
resistance tolerance is not a complete worst-case model.
[Automotive Relay Users Guide ASCTB237E202506, printed p6](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_usersguide.pdf).

## 3. Coil suppression: topology versus qualification

**Main relay D1:** cathode to MAIN_CTRL_FUSED_POS, anode to K1_COIL_LOW is
correct ordinary flyback polarity. Conditional SS16-E3/61T is 1 A / 60 V.
Its 0.75 V maximum is specified at 1 A / 25 C pulse conditions. The illustrative
14.7+0.75=15.45 V drain screen is not an all-temperature transient bound.
The diode slows release; K1 is not the actuator emergency-stop contact.
Its non-repetitive surge figure cannot qualify repetitive coil operation.
Exact E3 is commercial grade, not the HE3/HM3 variant.
[Vishay SS16 datasheet 88746, pp1-2](https://www.vishay.com/docs/88746/ss12.pdf).

**Actuator relays D4/D7:** bidirectional TVSs across the unsuppressed coils
are topologically appropriate for both current directions. An ordinary diode
or a unidirectional TVS could change the release behavior and is not equivalent.

SMAJ18CA reference data: 18 V standoff, breakdown 20-22.1 V at 1 mA;
29.2 V maximum clamp at 13.7 A / 25 C. The low-side-OFF screen is
14.7+29.2=43.9 V against 60 V VDS. This is only a room-reference arithmetic
screen, not the actual approximately 73 mA coil waveform or an overshoot bound.
Its 400 W rating uses specified 10/1000 us conditions, mounting and temperature
derating; it is not a continuous or arbitrary repetitive-energy allowance.
[Littelfuse SMAJ datasheet, revision GD.12/02/25 V.1, pp1-4](https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d).

**Release-speed recommendation gap:** Panasonic printed p3 section19 recommends
at least 24 V zener suppression for a 12 V coil and warns that suppression can
slow release, reduce electrical life and cause light welding. SMAJ18CA's
breakdown range does not demonstrate that recommendation. A bidirectional TVS
is not automatically identical to the guide's illustrated circuit. Keep D4/D7
TBD. Evaluate a maker-compatible faster-release network together with MOSFET,
gate-feed and mushroom ratings; no higher-clamp part is adopted in this pass.
[Panasonic users guide, printed p3 section19](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_usersguide.pdf).

No exact usable CB/CP coil inductance or stored-energy specification was found.
For a linear fixed-L model, E=0.5*L*I^2 gives 12.573 mJ per henry for K1 and
2.635 mJ per henry per CP at the above minus-10% currents. These are NOT
energy bounds: actual inductance varies with armature state and current.

## 4. Two distinct turn-off cases must be tested

1. Inhibit makes Q2/Q4 OFF while the positive emergency feed remains connected:
   coil-low rises positive. Drain stress is approximately supply plus coil
   clamp plus wiring overshoot, not clamp voltage alone.
2. Mushroom NC opens the positive feed while low-side MOSFET remains ON:
   coil-positive can swing negative. The opening NC contact can see approximately
   supply plus reverse coil clamp. R5/R12 also feed the negative excursion
   into the forward gate-clamp D5/D8 path; check resistor pulse energy, gate VGS,
   clamp current and any connected indicator/status circuitry. The 46.44 mW
   normal DC resistor screen does not bound this pulse.

Simultaneous NC opening and MOSFET turn-off requires checking the actual
common-mode waveform; neither ideal case alone proves its node voltages.

D4/D7 handle coil energy only, not MDD20A regeneration or SO-101 backfeed.
Upstream D2 can be isolated when contacts open; stored/external energy can
retain output voltage. A welded K3/K5 contact can retain actuator power despite
coil removal. Auxiliary healthy status is not proof that a power contact opened
and this is not a certified redundant emergency-stop architecture.

## 5. Smallest physical closure package

Before physical release, provide:

- Exact mushroom NC contact-block model, DC inductive rating and wiring length;
  an AC-only rating is insufficient. Define required emergency power-removal
  time, intended switching repetition/life and battery/temperature corners.
- K1/K3/K5 actual make/break current and voltage waveforms, input capacitance,
  startup/inrush, standby duty and downstream regeneration/backfeed envelope.
- Coil-current and contact-release/bounce waveforms for inhibit, NC opening
  and simultaneous removal. Bound VDS/VGS including overshoot, suppressor
  integral(V*I*dt), repetition/thermal load and resistor/gate-clamp pulse stress.
- Qualified relay/connector footprints and sample fit, including K1 rectangular
  openings and CP's project-owned pad IDs. No footprint is released here.

These require a separately authorized supervised procedure with current
limiting and safe arm support. Do not deliberately stall motors/servos.
No simulation or hardware test was run. Release restores actuator power as
approved; fresh STM drive / Orin arm UI motion permission remains required.
That firmware/software implementation is still deferred, not supplied by ERC.

Reproduction, backup and independent review are recorded in
`../docs/agentic/work/pcb-a-relay-integration-20261010.md`.
