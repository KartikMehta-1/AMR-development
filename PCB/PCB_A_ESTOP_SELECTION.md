# Emergency mushroom selection

## Current 2026-10-10: IDEC XW1E-BV412MR

Gold-on-silver integral2NC+1NO supersedes the cost-first ABB candidate below.
22mm panel/40mm red head; screw terminals and short supported local harnesses.
No new control, PCB-A BOM part or connector allocation. DriveNCJ9.3/.4;
armNCJ9.6/.7; floatingNO/remote470ohm1% EOLJ8.17/.18; A-sideR63=470ohm1%.
Never join auxiliary return locally to the PCB-C display/LED ground.

ClosedNO current about7mA improves current margin, but openNO voltage is only
about1.5-1.7V due to parallel EOL, below the maker3V/5mA reference. Therefore
minimum-load reliability is HOLD. NC inductive duty, fit, waveforms and release
time also require qualification. [Component closure](PCB_A_COMPONENT_CLOSURE.md)
and [circuit packet](_design_completion_20261010/circuit_choices.md) contain
the updated supervisor/buffer and remaining gates. No purchase or safety release.

Primary [IDEC exact part](https://www.idec.com/en-eu/switches-indicator-lights/switches-pushbuttons/emergency-stop-switches/xw-22mm-estop/xw1e-bv412mr).

## Archived ABB candidate - superseded, not current wiring or selection

Updated: 2026-10-10. User authorized schematic annotation of the proposed
low-cost assembly after closing KiCad. NOT a purchase, harness or safety release.
No electrical circuit, connector allocation or component value changed.

## Complete off-board assembly

| Part | ABB order code | Qty | Role |
| --- | --- | ---: | --- |
| MPET4-10R | 1SFA611523R1001 | 1 | Red 40 mm, maintained, twist-release mushroom head |
| MCBH-00 | 1SFA611605R1100 | 1 | Required three-position contact holder |
| MCB-01 | 1SFA611610R1010 | 2 | Two separate positive-opening NC blocks, drive and arm |
| MCB-10 | 1SFA611610R1001 | 1 | Separate NO auxiliary position-status contact |

This assembly is panel-supported and has screw-terminal blocks. It is NOT
a directly soldered PCB-C switch and is not populated on PCB-A. Retain short,
strain-relieved panel harnesses; mechanical drawing, contact retention, release
clearance and disconnection behavior still need review when PCB-C is designed.
Do not fabricate a solder adapter to an ordinary screw-terminal contact block.
PCB-C itself has no native schematic yet; these are off-board interface notes.

The [ABB application guide](https://library.e.abb.com/public/9160c163a4b548d5ab0fc26a9151958e/Emergency%20stop%20product%20application%20guide%201SFC151012L0201.pdf)
supports MPET4, MCBH-00 and standard MCB blocks. Do NOT substitute five-position
MCBH5-00 or MCBL microswitch blocks: the guide excludes them for this assembly.
The head alone does not include holder or contacts.

## Logical harness mapping, unchanged

| PCB-A interface | Off-board function |
| --- | --- |
| J9.3 -> drive NC -> J9.4 | Independently interrupt K3 coil/control feed |
| J9.6 -> arm NC -> J9.7 | Independently interrupt K5 coil/control feed |
| J8.17 -> NO with parallel remote 10k 1% EOL -> J8.18 | NO closes when pressed; released midpoint, pressed/short LOW, cable-open HIGH |

These are J8/J9 logical pin numbers, NOT contact-terminal labels. Both NC
blocks belong to the same physical mushroom but each serves a different branch.
Keep auxiliary contact/EOL floating from PCB-C display/LED ground and battery
control loops. EOL must be physically at the remote panel end, not PCB-A.
Verify actual terminal markings, cavity orientation and mate drawings before
releasing a physical wiring schedule. J9.5/.8 remain intentionally unused.

Emergency release restores actuator POWER if supply/inhibits allow it, never
motion permission. STM/Orin fresh UI Enable remains a separate deferred software
contract. Auxiliary status does not prove NC or power-relay opening; two NCs
serving separate branches are not a redundant monitored safety system.

## Compatibility holds - resolve before ordering or connection

The [ABB 2025 catalog, p64](https://library.e.abb.com/public/efade81d3dd64f6e9c98b4700b9adf4d/1SFC151007C0201_RevE3_Pilot%20devices%20catalog%20-%202025-04-03.pdf)
gives the standard-contact minimum reference 24 V / 5.6 mA and DC-13 reference
ratings 5 A at 24 V, 0.55 A at 125 V and 0.27 A at 250 V. These do not qualify
our lower-voltage circuits merely because their currents are below a maximum.

- NO auxiliary: R63 feeds 3.3 V through 10k; contact closed current is about
  0.33 mA. Released EOL current is about 0.165 mA. Reliable low-level switching
  is NOT established. No status-interface redesign was performed.
- NC coil loops: pack roughly 10-14.7 V scenario remains below the published
  voltage reference. Exceeding 5.6 mA alone does not establish minimum-load
  reliability. Require exact maker evidence or a suitable alternative.
- DC inductive interruption: contact stress depends on pack PLUS reverse coil
  clamp/overshoot, actual coil energy, hot behavior and release time. Suppression
  and switching duty remain held under the relay switching/suppression review.
- Source ERC and annotations are not certification or physical qualification.

## Indian sourcing evidence

Previous-turn displayed ABB eMart offers: head about Rs310, holder Rs37,
NC Rs51 each and NO Rs54; about Rs503 in parts. Checkout GST/shipping,
quantity, authenticity and availability require fresh confirmation. Holder
listing technical metadata appeared copied from a contact block: order by the
exact MCBH-00 code and confirm the correct item, not its erroneous table.

[Head](https://shop.in.abb.com/1sfa611523r1001/mpet4-10r-emergency-stop.html),
[holder](https://shop.in.abb.com/1sfa611605r1100/mcbh-00-contact-block-holder.html),
[NC](https://shop.in.abb.com/1sfa611610r1010/mcb-01-contact-block.html),
[NO](https://shop.in.abb.com/1sfa611610r1001/mcb-10-contact-block.html).

Price shortlist is provisional, not a purchase instruction. Close all contact
compatibility holds before treating this as a final selected component.
