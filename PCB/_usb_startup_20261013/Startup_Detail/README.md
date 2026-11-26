# USB startup guard — isolated KiCad detail

2026-10-13 engineering proposal. Open `PCB_A_USB_Startup_DRAFT.kicad_pro`.
This is an A4 one-sheet detail, NOT a new PCB or integrated main-board change.
It supplements the frozen [RevB proposal](../../_usb_margin_20261013/OV_Revision_B/README.md).
**Startup/brownout qualification remains HOLD. Do not fabricate or energize.**

## Function and exact proposed wiring

A reference supervisor holds the hub power-switch enable down while its local
control rail is below the reset threshold. An open-drain buffer separately
holds it down when RevB's OV/service logic refuses power. Only when both release
does a reference-fed pull-up allow U9. This avoids clamping a push-pull logic
output through the previous100Ω path. Intended healthy operation remains
normally ON, STM service request HIGH→OFF, STM reset/HiZ→return ON subject to
healthy protection and no U9 latched fault. This does not grant motion permission.

| Local ref | Selected nominal MPN | Pin/node map |
| --- | --- | --- |
| U4 | TLV803EA24DCKR | SC70-3:1GND→PACK_NEG,2RESET_N→GUARDED_EN,3VDD→REF_2V5 |
| U5 | 74AUP1G07GW,125 | TSSOP5:1NC marker,2A→USB_ALLOW,3GND→PACK_NEG,4Y_OD→GUARDED_EN,5VCC→REF_2V5 |
| R15 | CRCW0805150KFKEA | 150k1%,100ppm/K; REF_2V5→GUARDED_EN |
| R16 | CRCW0805220KFKEA | 220k1%,100ppm/K; GUARDED_EN→PACK_NEG |
| C1/C2 | C0805C104K5RACTU | 100nF50V X7R10%0805; each IC's local supply bypass |
| X1/U9 | Existing endpoint context ONLY | Stiff RevB USB_ALLOW input / existing U9 EN/UVLO output; excluded from BOM and board |

References are local placeholders, NOT permission to overwrite main U4/U5 or
R15/R16. In an eventual combined RevB variant, REMOVE direct100Ω R15 and33k
R16, replacing them with this150k/220k network. Feedback1M stays on stiff
USB_ALLOW, never GUARDED_EN. Six physical parts shown mean four additions
(two ICs/two capacitors) plus two resistor replacements: net whole-detail count
would be27, not29. No existing comparator output is tied to another push-pull
output. Main R45=33.2k, F8→converter→U9→RSH4→hub, connector allocations and
main Q6 circuit remain unchanged. No connector signal has been added.

## Evidence and primary gates

[Lead analysis](../startup_design.md) records the actual maker test conditions.
The primary's two numerical/wording corrections below supersede its service/OFF
sink upper and any extension of the zero-rail result to nonzero supply; the lead
report remains dated, unmodified evidence. See [independent review](../independent-review.md).
Saved maker pin drawings were visually inspected: TLV803E RevJ page4 and
Nexperia Rev12.1 page3. Selected nominal standard KiCad footprints are
`SOT-323_SC-70` and `SOT-353_SC-70-5`; pin-number sets match the exact selected
packages. Physical land/body/sample/stencil/process fit remains a separate gate.
The [Vishay manufacturer part-code table](https://www.vishay.com/docs/20035/dcrcwe3.pdf)
supports the two0805/1%/100ppm/K resistor selections; aging is not in the±2%
initial-plus-temperature model.

Saved native SHA256 bb800135a67613b775d9244954d4669547070e39c68187da6680919381a214fb.
Fresh XML:8components (6physical+2excluded contexts),5nets including intentional
U5NC singleton. ERC0. Exact four signal-net memberships, isolated NC, MPNs,
maker pin functions/types and nominal footprint numbering PASS. Primary final
full-page/close-view visual PASS after a verified-backup footer/title repair;
electrical graph and other objects were preserved. Whole PCB-A pages were not
re-reviewed. No guard PCB exists, so no guard DRC/copper or physical pass is claimed.
Independent focused review status is recorded in the work packet, not assumed.

[Fresh preview](../startup-page.png), [read-only checker](../verify_startup.py).
[Current source checks](../startup-source-checks.json) and
[maker/India procurement observations](../startup-procurement.md) are separate
from physical qualification or an ordering approval.
The builder only emits a patch for absent files and refuses overwrite.
Historical native/XML before the cosmetic repair are in `backup-before-visual/`.

## Conditional calculations — not guarantees

For REF2.498..2.502V, resistor±2% and allocated combined released-output
leakage±1.2µA: EN1.353729..1.618290V; minimum enable margin123.729mV above
U9's1.23V criterion. Service/OV buffer sink load≤17.4704µA INCLUDING allocated
positive0.35µA leakage from released U4, still below the20µA low-level row;
this allocation does NOT guarantee supervisor leakage at actual2.5V. Supervisor load
screen3.5711µA at0.7V and10.3738µA below1.7V. These match selected maker
test rows only where the stated input/leakage/load conditions hold.

The below0.7V passive screen0.498435V uses0.85µA buffer+U9 and EXCLUDES unknown
supervisor injection. Allocating an additional0.35µA gives0.529521V, only
10.479mV below0.54V; that supervisor term is NOT guaranteed in this rail segment.
Conservatively including base Ioff+additionalΔIoff+U9=1.6µA at held-ZERO supply
gives0.145557V before any unknown supervisor term. At REF0.2V the supply-fed
pull-up must also be included: maximum0.264476V with the same resistor/leakage
allocation. Neither is a total off-state guarantee or a substitute for unknown
supervisor injection and intermediate-input/sub-operating-supply behavior.

## Integration gates

- Obtain/qualify maximum positive U5 output injection for arbitrary A=0..VCC
  through the undefined-input interval:≤5.376µA in the sub1.7V clamp-load budget.
  Published IOZ tests only HIGH A. Open-drain topology is not proof of that bound.
- Confirm supervisor release leakage at actual2.5V, and bound both devices'
  behavior below their specified supply/control regions. Below0.7V, open or
  backpowered REF, missing return and reference-source identity remain HOLD.
- Bound reference settling and both input-transition requirements, falling-rail
  propagation/discharge, EN capacitance, U9 delay and resulting fault energy.
  A nominal200ms reset release is not proof of precision-reference settling.
- Complete unchanged RevB common-mode/supply accuracy, exact2.5V LVC Schmitt/ICC,
  raw-sense/input-clamp/backfeed, noise/aging/ground and dynamic OV budget.
- Independent protection review then controlled main integration; physical6A,
  hot-loop/layout, module/capacitance/harness/connector and thermal tests follow.

No supplier query was sent; no order, simulation, firmware/runtime, hardware
test or manufacturing output was produced.
