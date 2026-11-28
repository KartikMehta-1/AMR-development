# PCB-A power-harness coding draft

Current checkpoint: J2/MOD1/J6 earlier fixed-terminal transfer is present in
the saved PCB; J3/J4 now share the J6 Wurth691137710002 part as well.
No J3Micro-Fit/J4XT30 board-end mates. Pin1 respective positive, pin2PACK_NEG;
distinguish ARM7.5V / ORIN protected battery / USB5V with cable/board labels.
See [completed source/PCB transfer](_connector_arm_standardization_20261101/status.md).
Other connector families and F1 external fuse loop remain unchanged.

## 2026-11-01 fixed terminal update

Schematic and PCB J2/MOD1/J6 now use fixed wire-clamping terminals. J3/J4 also
share the J6 part under the latest update. H02 drive and H03/H04 arm-converter bundle names remain useful as wire
labels, but their Phoenix1777833 plugs and COMBICON coding accessories are no
longer required. F1/H01 retains its special two-positive-node Phoenix fuse loop.
J6 no longer requires its former Mini-Fit cable housing/crimp contacts.
J1/J8/J9/J10 remain unchanged. Label every fixed-terminal wire by net and
destination; no connector key prevents a manually miswired terminal. Retain
strain relief, polarity/continuity checks and power-off service. MOD1 quantity
is TWO terminal blocks; four logical nodes remain IN+/IN-/OUT+/OUT-.
See [status](_terminal_simplification_20261101/status.md) and current physical maps.

## Current converter packaging —2026-10-13

User-approved direct integration places the Orin and USB converter components
on PCB-A itself. H05–H08 and their daughtercard-side partners are retired final-
assembly interfaces: their functions are now intended PCB copper, not connectors.
No converter IN/OUT harness should be purchased or built for the integrated
design. MOD1, F1, J2 and actual load outputs remain; their wrong-mate, polarity,
support and hot-current qualification is not waived. Actual applied source/board
state is tracked in the [integration task](../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md).

2026-10-12. Source plan, not a released harness, qualified coding pattern,
assembly instruction or permission to energize.

## Candidate and evidence

Phoenix CP-PC RD1701967 is a real coding-profile accessory: the manufacturer
describes insertion into connector coding ribs. Its packing quantity counts
individual profiles, not the six-profile star. It is a procurement candidate,
NOT proof that our exact2-pole header/plug pair supports all required codes.

Sources checked2026-10-12:

- [Manufacturer profile](https://www.phoenixcontact.com/en-us/products/coding-element-cp-pc-rd-1701967).
- [Selected1720796 header](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796)
  and [1777833 mate](https://www.phoenixcontact.com/en-us/products/pcb-plug-pc-5-2-stf1-762-1777833).
  Manufacturer operation notes prohibit plugging/disconnecting these COMBICON
  parts while energized or carrying load; screw flanges are retention, not isolation.
- [India distributor lead](https://in.element14.com/phoenix-contact/cp-pc-rd/coding-profile-terminal-block/dp/2916245).
  Indexed only; live product page failed, so no stock/price/MOQ assurance or order.

## Logical identities to distinguish

These are labels for required unique physical patterns, NOT selected rib cuts
or already-qualified insert positions. No factory pin numbering is inferred.

| Code identity | PCB-A interface | Pole1 | Pole2 | Wrong-mating risk |
| --- | --- | --- | --- | --- |
| H01 | F1 fuse loop | RAW+ to holder | FUSED+ from holder | BOTH POSITIVE; never a supply+/ground plug |
| H02 | J2 drive output | DRIVE_SW_POS | PACK_NEG | Emergency-switched battery, not regulated output |
| H03 | MOD1 input | ARM_CONV_FUSED_POS | PACK_NEG | Arm input fuse allocation |
| H04 | MOD1 output | ARM_7V5_UNSW_POS | PACK_NEG | 7.5V arm rail; never battery input |

Retired codes H05/H06 previously identified MOD2 input/output; H07/H08 identified
MOD3 input/output. Preserve the fused rail functions and downstream current path,
but do not allocate connector coding profiles to these retired interfaces.

Output-header pole numbers in the composite footprint are3/4, not1/2:
the table's pole1/pole2 means first/second electrical potential of each separate
2-pole connector. Keep the KiCad logical map1IN+,2IN-,3OUT+,4OUT- unchanged.
Corresponding MOD1 assembly ends use the matching functional identity; no circuit
is rerouted merely to match a housing-view drawing. Service/swapability never
permits interchange among different-voltage or differently fused interfaces.

## Gate before wiring/layout release

1. Verify exact current-revision header/mate accepts the selected coding accessory
   and that at least four mutually exclusive robust patterns are achievable
   for the four remaining listed interfaces (add any later same-family interface
   to the qualification matrix rather than assuming it cannot cross-mate).
   If not, use different approved connector families/position counts or a
   mechanically qualified secondary coding scheme; labels/color alone do not
   close the wrong-mate hazard. No arbitrary coding cuts are authorized here.
2. Capture header top view, mating face and wire-entry face separately. Prove
   actual pole grouping by continuity; each selected header has three PCB legs
   per electrical potential. Never multiply current rating by leg count.
3. Record harness lengths/gauge/insulation/ferrules or lugs, shielding/support,
   flange and wire-screw torque from exact maker instructions, current derating
   and losses at installed temperatures. Main-fuse external holder is separate.
4. Plan a de-energized pairwise wrong-mate matrix: every incorrect combination
   must reject mechanically before any electrical contact. Test correct pairs
   for retention/polarity and inspect coding inserts after removal/reinstallation.
   This is a future qualification plan, not an executed physical test.
5. Main OFF and emergency stop are NOT guaranteed service isolation. F1 has an
   unfused/raw battery pole; disconnect the battery and establish discharged
   rails before servicing. A later supervised procedure must establish that state.

No pins, footprints, harnesses or ratings were changed by this document. Coding,
contact exposure, thermal/current and mechanical qualification remain HOLD.
# 2026-11-01 J3/J4 common fixed-terminal wiring

J3 arm and J4 Orin now share Wurth691137710002 with J6 USB in the schematic.
J2 retains Wurth691218410002. All are fixed screw terminals, no mating plugs:
pin1 respective positive output, pin2 PACK_NEG. Retire J3 Micro-Fit/J4 XT30
PCB-end mating parts from the intended harness BOM; retain appropriate load-end
connectors. Clearly identify DRIVE / ARM7.5V / ORIN BATTERY / USB5V on each
cable and PCB, and provide strain relief. J3/J4 PCB transfer is pending; no
harness purchase/build release. See [checkpoint](_connector_arm_standardization_20261101/status.md).

