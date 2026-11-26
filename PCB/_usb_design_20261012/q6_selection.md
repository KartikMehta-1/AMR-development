# Q6 service-OFF selection and full monitor interval screen

2026-10-12. Bounded electrical-lead source proposal, not manufacturing release.
Only this report and `q6_monitor_calc.py` are written. Primary owns all native,
shared and previous-packet edits. No circuit energized, firmware run, purchase,
login, layout change, R45 change or old report rewrite.

## Selection for the standalone review candidate

Select **Nexperia BSS138BK,215**, SOT23/TO-236AB: **1=G,2=S,3=D**. Keep the
existing SOT-23 footprint and electrical endpoints. Replace Q6's inconsistent
`2N7002P - provisional`/onsemi NDS7002A metadata with exact maker/MPN/URL and
`DESIGN CANDIDATE; hot drive/reset/brownout qualification HOLD` status. This is
a selected, correctly labelled engineering candidate, NOT a fully qualified
hot-temperature switch. [Maker BSS138BK datasheet, Rev1, 4Aug2011](https://assets.nexperia.com/documents/data-sheet/BSS138BK.pdf).

Maker table: RDS(on) maximum **6.5ohm at VGS2.5V/ID10mA/25C**; IDSS maximum
**10uA at VDS60V/VGS0/Tj150C** (1uA at25C). IGSS maximum **+/-10uA at
VGS+/-20V/VDS0/25C**. The table does NOT guarantee hot2.5V RDS or hot reset-gate
leakage. Do not extrapolate a typical temperature curve into a catalog bound.

India listing checked by web search on12Oct2026: exact Mouser771-BSS138BK215,
indexed5781stock/quantity1/Rs25.16 (quantity10 Rs10.72). Both attempted live
page opens failed, so inventory/price are **indexed observations, not live
verified stock or a delivery promise**. No purchase made.
[Exact Mouser India listing](https://www.mouser.in/en/ProductDetail/Nexperia/BSS138BK215?qs=A1cBxND5mHIu7uZeHkM5Xw%3D%3D).

Rejected as a 3.3V-guaranteed drop-in: exact Nexperia2N7002P and PMV280ENEA
catalog RDS maxima are at5V or4.5/10V, not2.5/3.3V; the latter lacks a hot
IDSS maximum in the inspected table. Vth and typical transfer curves alone
do not prove a sub0.54V sink. OldBSH111 had a2.5V/150C7.4ohm bound but is
obsolete; current BSH111BK is a different datasheet and does not inherit it.
[2N7002P](https://assets.nexperia.com/documents/data-sheet/2N7002P.pdf),
[PMV280ENEA](https://assets.nexperia.com/documents/data-sheet/PMV280ENEA.pdf),
[obsolete BSH111 India listing](https://www.digikey.in/en/products/detail/nexperia-usa-inc/BSH111-215/763261).

## Actual source and bounded value proposal

Current full-root `main-after.xml` SHA256:
`90FDB35F7A3C7ED62DB509D93980DFDB2590051E25CC08982D42613E95D6EA05`.
Current Sheet06 SHA256:
`87F87D92154F9E61239A35CBC72A7D8CC2C73B80F0309B2D4A34A69C4012A3AB`.
Both read this task; Q6/current native metadata and values inspected directly.

- J10.27 OFF_REQ -> R47.2; R47.1 -> Q6.1/R48.2.
- Q6.2/R48.1 -> PACK_NEG. Q6.3 -> U9.1 EN/UVLO, R43.2/R44.2.
- R43=27.4k0.1%, R44=10k0.1%. Keep their actual values/monitor envelopes.
- Main source stays **R47=1k/R48=100k**. For the standalone candidate prefer
  **R47=330ohm/R48=10k, both1%**, >=0.125W,0805,>=50V,<=100ppm/K. This reduces
  floating-gate sensitivity while retaining sufficient normal3.3V drive.
  Resolve the old contradictory0.1% Value versus1% procurement field by using
  consistent1% fields in the candidate. The helper compares both pairs and
  allocates1% initial+1% over100K, not a change to precision-monitor envelopes.
- Retain U9 TPS259480LYWPR, existing R45 and service OFF/auto-returnON intent.
  New primary monitor is the earlier REF5025EIDR/TLV1821DBVR proposal, with
  **2.21M** EN-to-IN+ hysteresis. No fifth converter-interface signal.

## Full 2.21M model and signed leakage

Run `python PCB/_usb_design_20261012/q6_monitor_calc.py`. It prints only JSON;
does not write files.8192 independent monitor corners include the original
EN divider loading, reference0.08%, comparator +/-4.07mV, input biases+/-1.2nA,
senseR+/-0.15%, other monitorR+/-0.35%, and retained U9/comparator EN-current
allocation+/-100.1nA. Add Q6 **0..10uA drain-to-source sink**, i.e.
`EN injection = old signed allocation - IQ6`. No invented symmetric +/-10uA.
Model's nonnegative leakage assumes the gate actually remains at VGS0.

| Static screen | With Q6 hot10uA included |
|---|---|
| OV rising |5.197270663..5.240063954V|
| OV falling |5.191058532..5.234620475V|
| Raw converter DC plus allocated15mV AC |4.967006162..5.183737521V|
| Normal maximum below earliest rise |13.533142mV|
| Normal maximum below minimum falling/reset threshold |7.321011mV|
| Released EN minimum at normal rail extrema |1.251463376V|
| Released EN margin above U9 maximum rising1.23V |21.463376mV|

Q6 leakage lowers earliest rising threshold by0.345464mV. The falling interval
does not change: comparator LOW independently clamps EN within0..0.25V,
and Q6 leakage only reduces its required sink current within that envelope.
The helper asserts the leakage sign, falling invariance and positive conditional
reset/EN margins. It reproduces the old zero-Q6-leakage threshold bounds.

The retained100.1nA combines U9's+/-0.1uA maximum with the previous comparator
HiZ0.1nA allocation. **TI table5.7 places0.1nA in TYP, with MAX blank**, verified
in the coordinator's `tlv1811-page08.png`. Thus the old allocation is not a
guaranteed comparator bound even in normal operation, nor a qualified
POR/poweroff/brownout bound. Retain it for packet parity, clearly conditional;
close actual output leakage under supply/common-mode/POR conditions before
an all-errors claim. No new guaranteed maximum is invented here.
[U9 RevD](https://www.ti.com/lit/ds/symlink/tps25948.pdf),
[TLV1821 family RevE, table5.7/POR](https://www.ti.com/lit/ds/symlink/tlv1811.pdf).

## Drive, hot sink and reset assumptions

The following compares both pairs with the same temperature and conservative
10uA gate-current allocation. This allocation is deliberately broader than
typical low-voltage gate leakage, not a hot reset test-condition guarantee.

| Gate screen | Existing1k/100k | Preferred330ohm/10k |
|---|---|---|
| Required VOH at J10.27 for VGS>=2.5V |2.536221V|2.589234V|
| VGS with literal3.3V drive |3.255912..3.278303V|3.187165..3.201721V|
| VGS at VDDmin3.135V and VOHmin2.735V |2.696732..2.718679V|2.640926..2.654084V|
| Remaining VGS margin above2.5V |196.732mV|140.926mV|
| Worst DC GPIO source load |44.908uA|351.957uA|
| Initial uncharged-gate step upper screen |3.536mA|10.714mA|
| HiZ gate with10uA positive injection |1.02V|0.102V|

Use a **normal PCB-B supply acceptance >=3.135V** (3.3V-5%), not a claimed
Nucleo regulator tolerance. ST table55's <=4mA DC VOH=VDD-0.4 screen gives
2.735V at that supply, with candidate DC load below0.352mA. Require the exact
allocated push-pull GPIO/temperature grade and actual inter-board drop/ground
offset to satisfy that contract; the present firmware/pin-map inspection did
not show an assigned USB_HUB_OFF_REQ pin. The fetched DS10086Rev5 is marked
preliminary, so retain pin/grade confirmation as a release check.
[ST STM32F401xD/xE datasheet, table55](https://www.st.com/resource/en/datasheet/stm32f401re.pdf).

The preferred pair needs VDD>=2.989234V if the0.4V drop allocation applies.
At2.7V supply/2.3V VOH the2.5V gate-drive criterion FAILS; brownout is outside
the active-OFF guarantee. The10.714mA initial step is a capacitive transient
screen, not an actual measured GPIO waveform or a4mA DC VOH guarantee during
charging. Check the allocated pin's pulse/total-source limits, gate settling,
Miller injection and unpowered behavior. No firmware/pin assignment is made.

At raw<=23V, exact EN/ref/hysteresis loading demands <=0.842843mA. Using
the25C catalog6.5ohm RDS screen gives EN<=**5.478mV**, far below U9's minimum
complete-shutdown threshold0.54V. This is a room-temperature small-current
screen, not a guaranteed hot RDS calculation.

Hot acceptance proposal: verify effective VDS/ID<=**100ohm** while sinking
the full0.9mA envelope at worst actual gate/temp; the nodal100ohm screen gives
EN<=83.221mV and456.779mV margin. The absolute0.9mA/0.54V ceiling is600ohm,
but do not use that knife-edge value as an acceptance target. **100ohm is a
proposed measured acceptance criterion, NOT a maker-guaranteed hot resistance.**
Relative U9-ground/source-ground offset remains a separate margin deduction.

Reset/brownout is not fully closed by R48's name: the preferred10k pull-down
reduces the same10uA positive gate-injection screen from1.02V to0.102V. Even
0.102V is NOT the VGS0 IDSS test, so the10uA drain limit must not be silently
extended to that bias. This is a deliberately conservative diagnostic
allocation, not proof that the device actually leaks10uA into its gate at
reset. Catalog gate leakage was tested at20V/25C, not hot VGS0 with the drain
live. Verify actual cold/hot HiZ and LOW gate behavior,
gate-drain leakage, GPIO unpowered backfeed, Miller transients and slow rail
sweeps. Active OFF is not guaranteed below the stated VOH contract. A partial
controller brownout can give partial conduction; no new fail-safe policy is
implied. ReturnON means service request release, not clearing U9 latched faults.

## Remaining release gates and checks

Dynamic/aging/assembly/ground terms stay HOLD:15mV AC allowance is not a maker
dynamic guarantee; converter-fault slew, reference settling, comparator POR and
U9 turnoff delay need actual overshoot/energy qualification. No5.25V clamp,
6A continuous output, transient survival or fabrication readiness claim.
Keep native R45 unchanged until the complete primary monitor candidate passes
review. The present21.46mV EN and7.32mV reset margins cannot absorb unspecified
ground/aging/assembly drift or unbounded nonzero-gate channel leakage.

Required AMR context, electrical role-file fallback, complete electrical skill
and linked readability reference refreshed. Shared brief/handoff checkpoints
are older than the current source. Context-memory validator FAIL reported
changed snapshots; none rewritten. Initial git status inspected dirty work;
a later scoped status encountered a host ownership mismatch; a per-command
safe.directory read-only status then passed, no global Git configuration
modified. Only the two assigned files written; other coordinator-owned folder
evidence preserved. Source-only helper PASS. Native ERC/DRC/render,
simulation and hardware tests NOT RUN by this worker; no changed schematic
page exists, so visual gate is NOT APPLICABLE to these report-only edits.
Next owner: coordinator creates the standalone candidate with explicit holds;
independent reviewer checks net/pin/default/leakage model before any main-board
integration or rating changes.
