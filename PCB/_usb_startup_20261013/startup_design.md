# USB RevB startup guard — bounded proposal, 2026-10-13

## Recommendation and status

Add **TLV803EA24DCKR** and **74AUP1G07GW,125** after RevB's existing
USB_ALLOW node. Replace the direct push-pull-to-EN connection with two
open-drain sinks and a reference-fed pull-up. This is a small, reviewable
startup proposal, **not all-ramp/source-closed protection**. In particular,
the maker leakage conditions do not fully bound the undefined-input interval.
Do not draw this as guaranteed before the supplier/qualification gates below.
Main PCB-A, R45=33.2k, RevB native files and previous reports are unchanged.

Normally ON with valid supplies, active-HIGH STM service OFF, and return ON
after STM HiZ/reset remain the intent. This neither clears U9 latched faults
nor changes the F8/U9/RSH4 current path, motion, connectors or firmware.

## Exact source proposal

All grounds are quiet PACK_NEG. Functional references are local placeholders
for the primary author to allocate in a separate candidate.

| Part/node | Proposed connection |
| --- | --- |
| USUP | TLV803EA24DCKR, SC70-3/DCK; pin1 GND, pin2 active-low open-drain RESET→GUARDED_EN, pin3 VDD→REF2V5 |
| UOD | Nexperia74AUP1G07GW,125, TSSOP5/SOT353-1; pin1 NC, pin2 A→USB_ALLOW, pin3 GND, pin4 open-drain Y→GUARDED_EN, pin5 VCC→REF2V5 |
| RPU | REF2V5→150kΩ1%,≤100ppm/K→GUARDED_EN |
| RPD | GUARDED_EN→220kΩ1%,≤100ppm/K→GND; replaces candidate R16=33k only in this proposed guarded topology |
| EN boundary | GUARDED_EN directly to existing U9 EN/UVLO; remove candidate100Ω direct USB_ALLOW→EN path, never leave it in parallel |
| Feedback | Existing1M hysteresis resistor remains on stiff **USB_ALLOW**, not GUARDED_EN;499Ω/100k reference and11k/10k sense networks remain unchanged |
| Bypass | One100nF50V X7R at each new IC: KEMET C0805C104K5RACTU, primary's verified nominal selection; effective capacitance/layout remain physical gates |

TLV803EA24**DBZR** was not found in TI's order table; the exact2.4V part
confirmed here is **DCKR**, not an invented SOT23 variant. Its nominal200ms
release delay follows a qualified reference. The supervisor and output buffer
can pull EN down independently; neither must absorb the existing push-pull
output's short-circuit current. [TI exact orderable part](https://www.ti.com/product/TLV803E/part-details/TLV803EA24DCKR).

## Maker evidence and its boundaries

TI RevJ: RESET controlled from0.7V at≤15µA with VOL≤0.3V; at1.7V the
500µA test gives the same limit. Falling threshold2.4V±2%, hysteresis
0.9–1.5%, release130–270ms. RESET leakage≤350nA is tested at6V supply/pull-up;
do not silently turn that condition into a2.5V guarantee. Falling propagation
≤50µs is specified with particular overdrive/load, not arbitrary slow collapse
or high-capacitance EN. [TI supervisor, sections6–7](https://www.ti.com/lit/ds/symlink/tlv803e.pdf).

Nexperia Rev12.1:0.8–3.6V operation, −40..125°C; IOZ and Ioff≤0.75µA,
II≤0.75µA. IOZ test requires A HIGH; Ioff requires VCC=0. Its output-low
limit0.11V at20µA spans the operating rail range; at2.3–2.7V, input LOW≤0.7V
and HIGH≥1.6V. Input Schmitt behavior does not remove the specified200ns/V
transition constraint. Read the actual maker map, not a five-pin TI substitution.
[Nexperia datasheet, tables2/7](https://assets.nexperia.com/documents/data-sheet/74AUP1G07.pdf).

India exact-SKU catalog evidence: [element14India74AUP1G07GW,125](https://in.element14.com/nexperia/74aup1g07gw-125/ic-buff-dvr-low-pwr-n-inv-tssop5/dp/2164662)
listed325 UK-stock units, MOQ5 and₹23.91 each at5. This is an indexed
observation, not a reserved inventory/delivery/landed-price guarantee.
No account, cart, contact or purchase was used.

## Reproducible interval screen

Resistors include1% initial plus100K×100ppm/K: ±2%. Retain RevB's
conditional REF2V5=2.498..2.502V and U9 EN leakage±0.1µA. For released
outputs, allocate sink/source±(0.75+0.35+0.1)=±1.2µA:

`EN=(VREF/RPU-I_sink)/(1/RPU+1/RPD)`.

Enumerating all endpoints gives EN HIGH1.353729..1.618290V, at least
**123.729mV above1.23V**. These are conditional leakage allocations with the
test-condition limits above, not a newly established universal guarantee.
Service/OV OFF draws at most2.502/147k+0.1µA=17.1204µA, inside the
buffer's20µA low-level row; qualified LOW≤0.11V leaves430mV below0.54V.

At the supervisor's0.7V validity boundary, worst competing source current
is conservatively `(0.7-0.3)/147k+0.75µA+0.1µA=3.57109µA`.
Through1.7V it is≤10.37381µA, below15µA; above1.7V the500µA limit has
ample load margin. Ignore the ground return when counting clamp load,
which is conservative. Once reset is controlled, EN≤0.3V leaves240mV below
the0.54V shutdown criterion. The original100Ω path could demand milliamps
and is specifically prohibited in this connection.

**Critical missing term:** in the1.23..1.65V interval, LVC USB_ALLOW is
undefined. A is then not necessarily HIGH, so IOZ's stated test condition is
not assured. Open-drain architecture removes intentional positive drive,
but maximum positive current with an arbitrary intermediate A is not given.
At the worst sub1.7V point the allowable buffer injection is
`15µA-(1.7-0.3)/147k-0.1µA=5.37619µA`.
Obtain a maker maximum below that bound across A=0..VCC/temperature before
claiming this interval source-closed. The existing0.75µA is only a qualified
HIGH-state bound, not an extrapolation. This is the smallest next engineering
action; no additional transistor survey is required.

Known reference loads: existing OFF divider≤125.6µA, OV return≤25.2µA,
new pull-up≤17.1µA, plus both logic ICC and supervisor current. The old
77.25µA direct-EN logic load is removed. LVC now drives only hysteresis and
the new input, under approximately3.3µA, retaining its100µA output row.
Keep the1.2mA total reference-load allocation and existing ICC/transient
HOLD; nominal quiescent current is not a full-input ICC maximum.

## Power-state separation and remaining gates

- **Slow nominal rising reference:** controlled reset holds EN LOW from0.7V
  until the release threshold/delay, independent of LVC's early logic value,
  subject to the intermediate-input leakage gate. Falling thresholds are
  2.352..2.448V; maximum rising threshold2.448×1.015=2.48472V, below the
  modeled minimum2.498V by13.28mV. Release guarantees only adequate supply
  voltage, not that REF has reached its final0.08% accuracy or fully settled.
- **Held-zero local reference:** buffer Ioff0.75µA plus U9 injection0.1µA
  through the largest parallel150k/220k gives **77.327mV**. This exact-zero
  slice uses the base Ioff test and excludes both the additional ΔIoff term
  and undefined supervisor power-off leakage. Nexperia also specifies
  **additional ΔIoff≤0.75µA for VCC=0..0.2V**; its stated interval includes
  zero. Do not use the base-only slice as a conservative low-rail total.
  Carrying Ioff+ΔIoff+U9=0.75+0.75+0.1=**1.6µA** gives **145.557mV**
  through the same maximum parallel resistance90.973kΩ, still excluding
  unbounded supervisor injection. These are distinct screens, not a claim
  that both independent maxima must coincide at exactly zero. Even adding
  the healthy-state0.35µA supervisor allocation would not establish its
  actual unpowered leakage. Held-zero total behavior therefore remains HOLD.
- **Open or backpowered reference:** not held zero. Existing comparator
  input-clamp backfeed, missing return and reference/logic-open failures
  remain separate; voltage supervision cannot certify source identity or
  accuracy. No automatic ON or OFF behavior is claimed for these failures.
- **Below0.7V:** RESET undefined; buffer below0.8V is also outside normal
  operation. A passive-only0.7V screen reaches**498.435mV using0.85µA**
  (buffer0.75µA+U9 0.1µA only), below complete-shutdown0.54V by41.565mV.
  It excludes supervisor injection and is not the healthy-state1.2µA budget.
  Adding the **allocated, not guaranteed here**,0.35µA supervisor term gives
  **529.521mV at1.2µA**, leaving only10.479mV below0.54V. ΔIoff's explicit
  0..0.2V range does not justify applying it as a bound at0.7V; nor does the
  0.75µA HIGH-state IOZ test prove arbitrary-input current there. These are
  conditional passive screens only. This is why220k was
  selected rather than330k (which screens574.190mV). Neither undefined
  device's positive-current maximum is established in this rail segment;
  the passive calculation does not cure that gap. Full off remains HOLD;
  do not substitute U9's higher rising-enable threshold for complete-off.
- **Fast falling rail:** finite glitch/propagation delay and stored EN charge
  permit a transient interval before reset. Bound load capacitance, rail slew,
  reference settling, discharge and U9 delay/energy before dynamic claims.
- **Other RevB gates unchanged:** comparator common-mode/supply offset,
  exact2.5V LVC Schmitt/leakage/ICC, raw-sense clamping, timing/noise,15mV AC
  allocation, aging and ground shift. Removing EN load does not certify these
  terms or change the conditional16.492mV reset-margin model.

Do not claim a5.25V clamp,6A continuous assembly, fabrication or main-board
integration. Independent circuit review and a separate native candidate come
after the stated maker-data gap is accepted/resolved by the primary owner.

## Work evidence

Electrical-role fallback, required AMR context, domain skill/readability,
shared brief/protocol and own handoff refreshed; current RevB README/report
and saved native connections inspected. Snapshot validation FAIL: stale source
hashes; no rebaseline. Git status required a command-local safe-directory
exception because the sandbox user's SID differs; no global configuration
changed. Existing edits preserved. Only this new report written via apply_patch.
Endpoint calculation run with Python stdout only, asserted HIGH margin and
15µA clamp-load screen. No native/ERC/visual/simulation/hardware/purchase check
was performed for this undrawn proposal; source and visual completion are not
claimed. Primary retains native/shared ownership.
