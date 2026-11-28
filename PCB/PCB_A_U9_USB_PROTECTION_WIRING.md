# U9 USB protection: implemented draft and qualification checklist

Original draft: 2026-09-29. Checkpoint updated 2026-10-09.
Draft, not fabrication or energization approval.
Source: TI TPS25948 Rev D, https://www.ti.com/lit/ds/symlink/tps25948.pdf
Control transistor candidate: Nexperia 2N7002P,
https://assets.nexperia.com/documents/data-sheet/2N7002P.pdf

## Verified checkpoint and approved control default

Saved full-root netlist verifies U9 Value TPS259480LYWPR; IN 5/12 on USB_5V,
OUT 6/11 on HUB_SWITCH_OUT_POS with RSH4.1, and GND 8 on PACK_NEG.
The saved source also contains R42-R49, C30-C32 and Q6 with the EN/UVLO,
OVLO, DVDT, ILM and FLT circuits wired. ITIMER and SPLYGD intentionally have
no-connect markers. This was verified against the fresh full-root XML export
in `PCB/_layout_ready_20261008/final.xml`; it is not a completed rating or
powered-off interface qualification. R45 remains `TBD_OVLO_TOP`.

User approved normally ON with main power, returning ON after STM reset,
including when deliberately OFF before reset. This assumes valid supply and
no internal latched protection fault. It is not ON/OFF state retention.
Use an active-high OFF request through a gate-pulled-down N-MOSFET.
USB_HUB_OFF_REQ is already connected through Sheet 07/J10.27, the root and
the matching Sheet 06 hierarchical input. Connector numbering is preserved.
This supersedes the former unresolved polarity/default, not the guarded
cycling requirements. STM reset GPIO must be high impedance or low without
boot glitches; this requires PCB-B/firmware verification, not assumptions.

## New components (provisional unless explicitly TBD)

| Ref | Symbol | Value | Function |
| --- | --- | --- | --- |
| R42 | Device:R | 806 ohm 1%, >=0.125W | Approximate 6A current limit |
| R43 | Device:R | 27.4k 0.1%, >=0.125W | UVLO divider top |
| R44 | Device:R | 10k 0.1%, >=0.125W | UVLO divider bottom |
| R45 | Device:R | TBD_OVLO_TOP 0.1% | OVLO divider top; selection blocked on hub/converter voltage limits |
| R46 | Device:R | 10k 0.1%, >=0.125W | OVLO divider bottom |
| R47 | Device:R | 1k 1%, >=0.125W | Control gate series resistor |
| R48 | Device:R | 100k 1%, >=0.125W | Gate pull-down/default ON |
| R49 | Device:R | 1k 1%, >=0.125W | Fault signal series resistor |
| C30 | Device:C | 1uF 50V X7R | Input bypass |
| C31 | Device:C | 10uF 25V X7R | Output bypass |
| C32 | Device:C | 10nF 50V C0G or X7R | Output slew-rate control |
| Q6 | Transistor_FET:2N7002 | Value 2N7002P; Nexperia candidate | Pulls EN/UVLO low when commanded OFF |

Capacitors are nonpolarized. Keep effective capacitance/DC-bias and physical
layout constraints in qualification. Q6 exact orderable suffix/footprint must
be verified; 1=G, 2=S, 3=D for the selected SOT-23 device.

Pin numbers below match the current saved draft, including the present rotated
nonpolarized C30/C32 and R47/R48. Correcting this documentation did not rewire
them. Exact U9 YWP0012A footprint research is at
`_layout_ready_20261008/u9-footprint-review.md`; the standalone candidate is
unassigned and does not establish fabricator/assembly acceptance.

## Wiring

- U9.5 and U9.12 -> USB_5V, regular label.
- U9.6 and U9.11 -> HUB_SWITCH_OUT_POS, regular label -> RSH4.1.
- RSH4.4 remains HUB_5V_PROT -> J6.1 and U8 voltage sense.
- U9.8 -> PACK_NEG, regular label; all local returns below use this net.
- C30.2 -> USB_5V; C30.1 -> PACK_NEG.
- C31.1 -> HUB_SWITCH_OUT_POS; C31.2 -> PACK_NEG.
- U9.9 -> R42.1; R42.2 -> PACK_NEG. No capacitor, ADC wire or extra load here.
- U9.7 -> C32.2; C32.1 -> PACK_NEG.
- U9.10 ITIMER -> intentional no-connect; fastest available overcurrent response,
  no extra blanking capacitor for this first draft. No short to ground.
- U9.3 SPLYGD -> intentional no-connect, optional diagnostics deferred.
- R43.1 -> USB_5V; R43.2 -> U9.1 and R44.1 and Q6.3 (drain).
- R44.2 -> PACK_NEG; label U9.1 node USB_HUB_EN_UVLO, regular.
- R45.1 -> USB_5V; R45.2 -> U9.2 and R46.1.
- R46.2 -> PACK_NEG; label U9.2 node USB_HUB_OVLO, regular.
- Q6.2 (source) -> PACK_NEG.
- USB_HUB_OFF_REQ hierarchical Input -> R47.2; R47.1 -> Q6.1 (gate)
  and R48.2; R48.1 -> PACK_NEG. No pull-up to PCB-A power on this GPIO line.
- U9.4 FLT -> R49.1; R49.2 -> USB_HUB_FAULT_N hierarchical Output ->
  existing root/Sheet07/J10.28 path. PCB-B must add a 10k pull-up to its OWN
  local STM 3.3V and verify powered-off behavior. Do not use LOGIC_3V3 on
  PCB-A as this external signal's pull-up supply. Label that requirement in
  Sheet06. The interface remains incomplete until PCB-B is implemented.

Regular local node labels can be omitted if wires clearly join the components.
No new SPLYGD/PGOOD signal or connector pin is needed. INA226 U8 remains the
USB voltage/current/power telemetry source; U9 ILM is not wired to an ADC.

## Calculations and limits

- R42: ILIM nominal = 4834/806 = 5.998A. Not an instantaneous hard ceiling;
  IC/resistor tolerance and short-circuit response allow excursions. The 8A
  converter target is not a verified supply or hub rating. Confirm the highest
  limit against converter current-limit behavior, connector/cable and hub ratings.
- C32: nominal slew 5000/10000 = 0.5V/ms, about 10ms for a 5V rise. Not proof
  of successful startup; include hub/peripheral capacitance, active load, thermal
  stress and converter dynamics.
- UVLO nominal rising 1.2*(1+27.4k/10k) = 4.488V; falling approximately 4.114V.
  IC tolerance and divider error apply. This is brownout protection, not a
  guarantee that downstream USB voltage stays in specification.
- R45 must be selected from the real normal supply maximum AND hub absolute
  maximum, including comparator tolerance, resistor tolerance, leakage and
  transient overshoot. Nominal R45=R46*(Vtrip/1.2-1). For illustration only,
  34k/10k gives 5.28V nominal and about 5.18-5.42V across comparator/divider
  tolerances before leakage; that does NOT establish protection for a load
  limited to 5.25V. Therefore R45 is deliberately TBD, not 34k approved.
- Correct previous shorthand: TPS259480L actively current-limits persistent
  overloads. Thermal shutdown latches off; not every overcurrent event does.
  FLT high does not prove valid power: e.g. UVLO/OVLO do not assert FLT.
  SPLYGD is not comprehensive output-good feedback and remains unused.

## Remaining work before this sheet/design can be approved

1. Confirm R45 and UVLO, current limit, capacitor values and hot-start behavior.
2. Select transient suppression: input overshoot/TVS, output negative transient
   Schottky clamp and any required output-to-input clamp. Do not assume ceramic
   capacitors alone protect the IC against cable inductance under a short.
3. Determine whether output discharge is needed for reliable USB power cycling;
   characterize upstream VBUS backfeed and hub bus-powered fallback. U9 is not
   proof that all peripherals lose power when external hub power is removed.
4. Select MOD2/MOD3, RSH3/RSH4 resistance/power/footprints, F8 and high-current
   interconnects; qualify full drop/thermal budget. AUX/J7 remains DNP.
5. Resolve deferred Orin PGOOD/sense/carrier interface; reserve rather than
   fabricate invented diagnostics. Validate existing LM2596 and AP2112 stages.
6. Complete PCB-B pull-up/control/firmware integration, root sync, full ERC,
   independent safety review, exact footprints and PCB Power assembly acceptance.
7. USB cycling is guarded maintenance with supported arm and actuator power
   disabled. After return, re-enumerate and check readiness; never auto-enable
   actuators or resume missions. Power OFF also resets relevant U9 fault latches,
   so no automatic fault-retry loop is authorized.

The wiring list records the implemented draft, not a request to repeat completed
placement. Part selection, tolerances, transients, hub backfeed, PCB-B interfaces
and physical tests remain open; do not energize or release this draft.
