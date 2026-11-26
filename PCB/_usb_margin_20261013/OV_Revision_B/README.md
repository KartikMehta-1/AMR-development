# USB primary OV and service-control RevB — isolated draft

2026-10-13. Open `PCB_A_USB_Protection_RevB_DRAFT.kicad_pro` in KiCad9.
This is an editable replacement-control candidate, NOT integrated into PCB-A
and not a separate PCB. References are local to this detail; do not paste them
over main-board references. The older October12 wired-OR candidate remains
historical evidence, not an additional circuit to install alongside this one.

## Function

REF5025EIDR supplies the reference. Fused-PACK-powered TLV1812DR compares raw
USB voltage with the OV threshold in one channel and the STM's service-OFF
request with a1.25V reference in the other. Their two push-pull outputs pass
through separate resistor level dividers; they are NEVER wired together.
Reference-powered SN74LVC1G97DBVR is configured as an AND by grounding In1.
It drives existing U9's EN only when voltage is acceptable and service OFF is
not requested. Active-HIGH OFF_REQ still requests OFF; HiZ releases that request
under the stated healthy-supply/input-leakage conditions. It does not clear U9
latched faults or implement any robot motion enable.

The23 physical parts are3IC+16R+4C; two existing endpoint-context symbols X1
and U9 are explicitly excluded from BOM/board. This is NOT23 net additions to
PCB-A: old Q6/EN-divider/gate components would be removed/reallocated on eventual
integration. The complete power path remains F8→converter→U9→RSH4→hub, outside
this control detail. No panel/root connector or firmware pin has been changed.

## Design and checks

[Connection/value proposal](../protection_revision.md) and
[interval results](../protection-revb-calculations.json) match the actual graph:
25components/21nets, including five intentional REF NCs. Main PCB-A R45 remains
33.2k. The candidate has no PCB or routing. Fresh ERC0 and exact native
graph/component/pin/package checks PASS. The [primary author's review](../primary-review.md)
includes fresh full-sheet and close-view coverage. **Independent RevB review is
pending** because the reviewer stopped with an out-of-credits error; the prior
converter metadata review is not a review of this circuit. Status and next
actions are in the [work packet](../../../docs/agentic/work/pcb-a-usb-margins-20261013.md).
The reference, dual-comparator and six-pin logic maps were checked against actual
maker drawings, including the AND truth table; no generic five-pin logic remap.

Conditional model results: reset margin16.492mV; EN HIGH≥2.39045V and EN LOW
≤0.09972V. R16=33k, not the initial100k: exactlyzero logic-VCC with allocated
total10.1µA positive injection gives EN≤0.33997V, below the0.54V shutdown
criterion. Active output loading remains below100µA. These values do not
establish a complete accuracy or startup guarantee.

## Remaining holds

Comparator common-mode/supply error translation, exact2.5V Schmitt thresholds
and logic supply current/reference loading are not fully source-bounded. REF
ramp/partial brownout1.23–1.65V overlaps undefined logic behavior; exactlyzero
VCC is NOT the same as an open supply or a partially powered rail. Powered-off
PCB-A with live PCB-B input can backfeed through a comparator clamp despite
the4.7k limiting resistor. Raw sense above comparator supply, chatter/noise,
aging/ground offsets and fault slew/turn-off energy need explicit qualification.
Only4.89mV remains between latest modeled static trip and5.25V; it is not
dynamic overshoot headroom or an instantaneous clamp.

MPNs in this detail are nominal source selections. Murata100nF C1/C3/C4 family
has indexed lifecycle-warning evidence: confirm current lifecycle/stock or
select a manufacturer-verified active alternate before procurement freeze.
Effective capacitance/ESR, assembler fit/process and all physical ratings remain
open. **No fabrication, energizing, purchase or main-board integration approval.**
