# PCB-A primary USB overvoltage candidate — not integrated

2026-10-13 continuation: this is the dated first wired-OR candidate. A separate
[RevB detail](../../_usb_margin_20261013/OV_Revision_B/README.md) now replaces the
analogue wired-OR proposal with dual push-pull comparisons and Schmitt AND control.
Neither is integrated; do not install BOTH circuits or change main R45 from33.2k.
RevB improves conditional margins but retains documented accuracy/POR/physical holds.

Updated2026-10-13. Open `PCB_A_USB_OV_Candidate.kicad_pro` in KiCad9.
This one-sheet candidate illustrates11 NEW PCB-A parts, not an extra physical
board. Seven existing-context symbols are explicitly excluded from BOM/board.
It must not be copied wholesale over existing PCB-A parts.

U1 REF5025EIDR generates2.5V; U2 TLV1821DBVR compares divided raw USB output
against that reference with hysteresis. Both ICs are powered from fused PACK
input, so a failed5V output is not their supply. On overvoltage, U2's open-drain
output pulls USB_EN_UVLO LOW. Existing Q6 can independently request service OFF
on the same node. This is low-current control; hub load current still passes
through U9 and RSH4, not through the comparator or Q6.

New parts: U1/U2; R1/R2/R3=10k/1k/10k precision sense divider;
R4/R5/R6=4.99k/1M/2.21M reference/bias/hysteresis;
C1/C2/C3=100nF50V/1µF25V/100nF50V. Exact MPNs for the three bias resistors
and capacitors remain procurement tasks. U1 is E-grade, NOT an unspecified
REF5025 variant; U2 uses standard non-L pinout OUT1/GND2/IN+3/IN−4/VDD5.

Candidate future references are U14/U15, R72–R77 and C37–C39. Q6, R43/R44,
R47/R48, X1(GPIO context) and U9(EN-only context) are not additional PCB parts.
Proposed Q6 is BSS138BK,215 G1/S2/D3 with330Ω gate series/10k gate pull-down,
both1%. These changes have NOT been applied to main PCB-A. Existing R44/R47/R48
symbol pin1/2 orientation differs from this explanatory context; preserve the
real main pad/net identities on eventual integration.

The [Q6 report](../q6_selection.md) and
[reproducible calculation](../q6-monitor-results.json) include maker hot VGS=0
drain leakage. Static results remain CONDITIONAL: comparator HiZ0.1nA is typical,
not a guaranteed maximum; nonzero-gate/reset/brownout leakage and hot low-VGS
sink capability are not closed. Small margins do not establish an instantaneous
5.25V clamp or a guaranteed normally-ON behavior across all errors.

Fresh ERC0;18 graph components/15 nets;11 physical +7 excluded-context parts.
Independent source and bounded full-sheet/close-view readability PASS. No PCB
or routing for this candidate exists. Main R45 remains33.2k; proposed36.5k
backup requires COMPLETE monitor integration/review and a closed worst-case
budget first. No root hierarchy, panel connector or firmware changed.
