# PCB-A battery evidence and power-path review

Date: 2026-10-09. Source-only development; not a purchasing BOM, physical rating
freeze, manufacturing release or hardware approval.

## Decisions and progress

2026-10-10 physical continuation: F1 now has a nominal PCB header interface to
external fuse0498030.M in mechanically supported holder04980900ZXT. Phoenix
1720796/1777833 carries RAW+ outward and FUSED+ returning; neither pole is ground.
This is NOT a solder-mounted MIDI holder or qualified30A enclosed operation.
Coding, raw-path shielding/length, lugs/crimps/torque, mounting and hot ampacity
remain HOLD. [Holder/interface evidence](_physical_closure_20261010/f1-mounting.md).

**2026-10-10 relay update:** the user approved separate CP1a-12V / ACP331
relays for both K3/K5. Earlier mixed-coil calculations in this dated battery
review are historical. Current three-coil nominal20C screen at14.7V is4.0188W
before gates/other loads. See [common relay update](PCB_A_COMMON_RELAY_UPDATE.md)
for new F9/tolerance arithmetic; battery assumptions and rating holds remain.

- Keep the approved PCB-A/B/C architecture and provisional native F1 = 30 A.
  Do not increase it because the battery says 3C.
- Change Sheet 01 R1 from 100 ohm to **4.7k**. Specify 1% and at least 0.125 W
  with suitable temperature derating, working voltage and pulse capability.
  R2, D3, switch behavior and all connections remain unchanged. Exact resistor
  part/package is not frozen. A focused independent safety review accepted this
  bounded source change, not hardware readiness.
- Use **14.7 V as a provisional upper normal CV scenario**, not an absolute
  pack/transient maximum. Retain 12.8 V nominal; 10 V and 11 V calculations are
  examples, not chosen UVLO/BMS thresholds or guaranteed operating endpoints.
- Carry proposed **40 C exterior / 60 C local electronics air** into calculations
  and packaging constraints. User estimates 35-40 C ambient and permits cooling;
  enclosure design and actual temperature remain unverified.

## 1. Installed-pack evidence

| Item | Evidence / status |
| --- | --- |
| Brand, capacity, voltage, C marking | Supplied front photo confirms Pro-Range, 18000 mAh, 4Cell 12.8V 3C |
| Printed temperature | Photo says -20 C to 60 C; does not identify charge versus discharge conditions |
| Nominal energy | Calculated 12.8 V x 18 Ah = 230.4 Wh; not usable-energy or runtime proof |
| 3C interpretation | Calculated 18 Ah x 3 = 54 A; NOT verified BMS, harness or continuous installed rating |
| Cell/pack family | Probable IFR32650 4S3P LiFePO4 supplier-family match; exact installed SKU/revision remains unconfirmed |
| Connector | XT60 confirmed by user; exact manufacturer/variant, wires and thermal limits unresolved |
| BMS | Internal protection recorded historically; model, thresholds, delays and current/temperature limits not retrievable |

Photo preserved byte-for-byte at
[_battery_review_20261009/installed-pack-label.jpg](_battery_review_20261009/installed-pack-label.jpg).
The [current supplier category](https://robu.in/product-category/12v-12-8v14-6v/)
corroborates the probable pack family and points to the
[exact protected-pack listing](https://robu.in/product/pro-range-ifr-32650-lifepo4-18000mah-12-8v-4s3p-protected-battery-pack-3c/).
The latter's public extract did not expose a usable specification; a public
request returned a browser challenge. No bypass, authentication or supplier
contact was attempted. Similar cells, unprotected packs and other chemistries
were not substituted.

Unresolved: continuous/peak current and duration/duty; BMS overcurrent/short
circuit trip and delay; loaded cutoff, hysteresis and cell thresholds; charging
current/temperature; balancing; port topology; regeneration/reverse-current
acceptance; disconnect response; wires/contact ratings. Obtain external side/rear
labels or purchase SKU and supplier pack/BMS specification; do not open the pack.

### Future auxiliary battery monitoring (2026-10-09)

User believes the unused auxiliary connection has five wires. Reserve a future
battery-diagnostics requirement; count/pinout/function remain unverified. A4S
stack can expose five raw cumulative-voltage taps, which are not digital BMS
data and must not go directly to STM ADC/I2C or existing logic harnesses.
Do not identify pins by color or use these thin leads to power robot loads.
After external photos and exact pack/BMS documentation, choose documented
protected communications OR a protected high-impedance multicell front end.
No pack opening, live probing, new AFE or connector/pinout freeze is performed.
Cell spread can support diagnostics but does not itself measure capacity/SOH;
temperature/status are available only if their actual interface is verified.
See [selection register](PCB_A_INDIA_PARTS_SELECTION.md#5-future-five-wire-battery-monitoring).
The pack BMS remains independently responsible for its existing protection.

## 2. Charger evidence and voltage envelope

The repository's [EV200 charger PDF](https://robu.in/wp-content/uploads/2024/12/Pro-Range-Charger-4S-LiFePO4-14.6V-7A-with-Nylon-T-Male-1-1.pdf)
specifies 14.6 V +/-0.10 V and 7 A. Therefore 14.7 V is a useful normal CV-upper
scenario. Its recommended capacity is 30 Ah, not approval for this installed
18 Ah pack. The document conflicts internally: filename Nylon T versus table
XT60, and up-to-73 W versus 14.6 x 7 = 102.2 W. Verify the actual charger/lead;
the charger temperature range does not establish battery charging limits.
The stated ripple and transient behavior also prevent treating 14.7 V as an
instantaneous ceiling. No charging-while-running policy is newly authorized.

Before part freeze, define at-component minimum/maximum voltage including loaded
sag, harness/relay drops, charger conditions, regeneration and BMS disconnect.
Do not use the BMS's last-resort cutoff as the robot's ordinary shutdown target.
Future operational shutdown/UVLO choices need coordinated requirements; no new
firmware, relay rail or restart behavior is introduced here.

## 3. Main-gate heating correction: R1 / D3 / Q1

With old R1 = 100 ohm, 14.7 V and an ideal 12 V clamp, D3 dissipates 0.323 W.
At proposed 60 C local air and the candidate's standard-pad thermal model,
that implies about 166 C junction, exceeding its 150 C limit. This rejects
that particular unqualified device/layout combination, not every 12 V zener.
[Nexperia BZT52H Rev7](https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf)
specifies 330 K/W for standard pads; enhanced-pad figures require their stated
copper conditions. Its 12 V test point is not a guaranteed low-current clamp.

R1 = 4.7k resolves the normal-static heating screen without relying on an ideal
zener voltage. With 1% tolerance, Rmin = 4653 ohm:

- Any passive DC clamp: P_D3 <= V^2/(4R) = **11.61 mW** at 14.7 V, ignoring
  the pull-down load conservatively. Derivation: maximize Vz(V-Vz)/R over 0..V.
- R1 with gate shorted: P_R1 <= V^2/R = **46.44 mW**. Physical resistor
  selection still needs derating, working voltage and surge checks.
- Ideal 12 V illustration: D3 **5.45 mW**, R1 **1.55 mW**; not clamp guarantees.
- At illustrative 10 V, unclamped gate is **9.55 V**, or **9.54 V** at resistor
  tolerance corners before leakage. Low-current/hot zener and switch leakage
  still need checking. Even absent clamping, normal 14.7 V is below Q1's +/-20 V
  gate absolute maximum; this is NOT transient protection proof.

The [onsemi Q1 data](https://www.onsemi.com/download/data-sheet/pdf/nvrgs055n06cl-d.pdf)
include an on-resistance specification at 4.5 V gate. R2 = 100k retains the OFF
pull-down; higher R1 slows turn-on. Typical capacitance/Qg arithmetic does not
prove actual switching or relay release time. Keep D3 as a conditional 12 V
gate-clamp requirement; BZT52H-C12,115 is now a normal-static candidate, not an
automatically selected manufacturing part. Transients, hot leakage, gate/Miller
behavior, panel-switch minimum load and coil suppression/release remain open.

## 4. Battery power, protection and shunt screens

All values below are allowances or algebraic scenarios, not measurements.
Keep the historical 5 W control allowance explicit and unqualified. Assumed
converter efficiencies: logic/arm 85%, Orin/USB 90%.

| Non-drive load case | Battery input | Converter loss only | Input at 12.8 V | Input at example 11 V |
| --- | ---: | ---: | ---: | ---: |
| Allocations: logic 6.4 W, USB 23 W, Orin 63 W, arm ceiling 37.5 W, control 5 W | 152.2 W | 17.3 W | 11.89 A | 13.84 A |
| Capacity scenario: logic 10 W, USB 40 W, Orin 75 W, arm ceiling 37.5 W, control 5 W | 188.7 W | 21.2 W | 14.74 A | 17.15 A |

Add measured **MDD20A battery-branch input**, not the sum of motor winding
currents or the 30 W motor marking. Example only: adding 10 A drive at 11 V
gives 23.84 A or 27.15 A respectively. Startup/inrush is a separate case.

[Littelfuse MIDI data](https://www.littelfuse.com/assetdocs/midi-32v-bolt-down-series-data-sheet?assetguid=b55e8034-180d-40f6-a0a7-bebc2d4a94f5)
give the 30 A fuse's typical allowed load as 28 A at 20 C, 24 A at 65 C and
22 A at 85 C. Use the 65 C row as a conservative screen for proposed 60 C local
air, NOT a guaranteed installed current ceiling or electronic trip setting.
Its listed 60 A opening range is 3-100 s: the 30 A fuse is not instantaneous
current limiting. Do not increase F1 to 40 A to hide dropout/nuisance opening.
Coordinate fault interruption and clearing energy with actual BMS/fault current,
holder, both conductors, connectors, contacts, shunt and copper/busbar assembly.

F1 cannot protect the upstream battery-to-F1 wiring: minimize and mechanically
protect that segment. A connector headline rating is not enclosure qualification.
Current native RSH1 = 1 milliohm CSS4J-4026R-1L00F gives **0.576 W/24 mV
at 24 A**, **0.9 W/30 mV at 30 A**, and **2.916 W/54 mV at 54 A**. Its maker
8 W reference applies at 70 C TERMINAL temperature, not enclosure air.
The 54 A case is only an illustration,
not approval for 54 A. Exact shunt continuous/pulse, mounting and Kelvin ratings
remain open. RSH1 measures the switched system bus and excludes upstream F2;
it is not complete whole-pack coulomb counting.

## 5. Cooling and physical development

Converter loss alone is approximately 17-21 W in the above scenarios. Conditional
mixed relay coils add about 3.7 W at reference resistance/full charge; actual
temperatures, contact losses, U9, wiring and components add more. Compute/hub
consumption inside the same enclosure must also enter its heat balance; converter
loss alone is not the whole enclosure heat load.

Reserve cooled converter/relay space, accessible fuses, short qualified main
current paths and independent quiet Kelvin routes. Give the battery a cooler
zone away from exhaust/heatsinks; the printed 60 C limit does not justify a
60 C battery bay or charge temperature. Fans need a power allocation, airflow
path, dust/vent constraints and loss-of-airflow assessment. No fan size, PCB
outline, stackup or trace width is frozen without geometry and measured loads.

## 6. Validation and next work

Fresh before/after export: **195 components, 135 named nets, ERC 0 -> 0**;
only R1's electrical value differs, all pin/net memberships preserved. Sheet 01
explanation was updated in place; no other native file was intentionally edited.
Backup and before/final evidence are under `_battery_review_20261009`.
See build log for the bounded final visual result and exact commands. ERC is
not rating qualification. No simulation, energizing, purchase, motion or release.

Next: verify exact relay physical pin maps and duty, real converter/carrier/hub
identities, shunts/connectors and protection corners. Battery information missing
above remains an explicit release gate, not a reason to restart the schematics.
