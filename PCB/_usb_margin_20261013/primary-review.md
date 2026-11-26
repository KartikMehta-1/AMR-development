# USB RevB checkpoint — primary author's review

2026-10-13. Source-only review of the saved isolated control detail. This is
**not an independent review**. The assigned independent reviewer stopped with
an out-of-credits error before returning a RevB result; its earlier converter
metadata review does not qualify this different circuit.

## Findings and disposition

| Priority | Finding | Required disposition |
| --- | --- | --- |
| P1 before integration | REF ramp/partial brownout can overlap U9's enable region while the logic gate is outside its guaranteed supply range. | Keep integration HOLD. Resolve the startup guard and power-loss behavior; the exactly-zero supply calculation is not a substitute. |
| P1 before protection freeze | The static upper-trip margin is only 4.891 mV under conditional comparator/reference/input bounds. Common-mode error, exact 2.5 V Schmitt limits and intermediate-input logic current are not completely bounded. | Obtain guaranteed maker evidence or revise the control/voltage budget. Do not describe this as a guaranteed 5.25 V clamp. |
| P1 before interface freeze | A live PCB-B OFF request can inject into an unpowered PCB-A comparator. Raw USB sense above the comparator supply can leave its valid input range. | Resolve powered-off/backfeed and input-fault behavior, not just maximum current. The 4.7 kΩ resistor is limiting, not isolation. |
| P1 before release | Independent RevB design/source/readability review is missing. | Resume one focused reviewer against the frozen hashes; no redundant review of unchanged main-board sheets is needed. |
| P2 before procurement | C8 and RevB C1/C3/C4 use a Murata family with an indexed maker lifecycle warning. Current lifecycle and stock were not live-confirmed. | Confirm the exact suffix or select a manufacturer-verified active alternate. Nominal electrical selection is not purchase readiness. |
| P2 before routing/operation | Ripple/chatter, turn-off delay and energy, effective capacitor values, total hot loop loss, current capability and assembly process are unqualified. | Keep these in the electrical/physical acceptance packet. No current-limit increase, bypass or fabrication release. |

## Electrical/source checks

RevB schematic SHA256:
`f471189b4c27d7dc859cab7d7a87b54608ce9442cd3213a9e8f4f87256c3c711`.
Fresh native XML/ERC/SVG exports were produced from this saved source.
Exact net graph and pin/package assertions PASS: 25 graph components, 21 nets,
23 physical components and two existing endpoint-context symbols excluded from
BOM/board. ERC: zero findings. No board exists for this control detail.

Confirmed in the graph: comparator outputs remain separate, AND-select In1 is
grounded, hysteresis samples USB_ALLOW before R15, and R16 is 33 kΩ. The detail
does not bypass U9/RSH4 or introduce a new connector or motion-control signal.
The deterministic interval helper reproduces the saved calculation JSON;
this verifies arithmetic and its stated assumptions, not device simulation.

Converter metadata checker PASS after fresh native XML/ERC/DRC: all 17 electrical
MPNs selected, only the intended hidden metadata delta, unchanged graph/values/
footprints/UUIDs. Board remains byte-identical, zero geometry/parity findings,
50 unconnected items and no copper routing.

## Visual coverage

Primary visual gate: **PASS for this one RevB page only**, after the existing
repair checkpoint. Fresh full A2 overview plus reference/sense/hysteresis/service,
comparator/dividers, logic/EN, GPIO and note close views were inspected. No
observed text/symbol/wire collisions, clipping or unintended wire crossings.
Intentional endpoint-context symbols are visibly named and excluded from BOM.
No whole-project readability pass or independent RevB visual pass is claimed.

## Preserved sources and evidence limits

Main PCB-A Sheet06 and PCB bytes match the work-packet baseline. Main R45 is
still 33.2 kΩ; its old control circuit has not been replaced. The reviewed Orin
board and USB converter board also retain their recorded hashes.

KiCad CLI 9.0.6 printed denied optional Documents/registry setup writes under
the sandbox, but the actual exports completed with exit code 0 and reports were
read. No host settings were changed to suppress those messages.
Context-snapshot validation FAIL remains an existing stale-snapshot condition;
current task sources were read, not blindly rebaselined. No simulation, runtime,
firmware flashing, purchasing, energizing or physical acceptance was performed.
