# J8/J10 horizontal IDC alternatives — 2 November 2026

**Migration completed later in this task:** canonical schematic, PCB, fields,
notes, horizontal footprints and provisional models are now updated. See
[saved-result status](status.md) for acceptance evidence and remaining physical
harness/fit holds. The original research below records the selection basis;
its prospective migration wording is historical. No purchase was made.

Original research scope:
User requested mating axes parallel to PCB, like J9. Current source queried
through Konnect: J8 DS1013-20SSIB1-B-0 / PANEL_UI (20 contacts), J10
DS1013-40SSIB1-B-0 / PCB_B_POWER_CONTROL (40 contacts).

## Recommended documented family

| Reference | Proposed part | Arrangement | Supplier listing |
|---|---|---|---|
| J8 | CONNFLY DS1013-20RSIB-B-0 | 2x10, 2.54 mm, right-angle THT keyed male box header | TME ZL231-20KG abbreviates the MPN as DS1013-20RSIB; Rapid lists full suffix |
| J10 | CONNFLY DS1013-40RSIB-B-0 | 2x20, 2.54 mm, right-angle THT keyed male box header | TME ZL231-40KG |

[Manufacturer DS1013 drawing](https://en.connfly.com/static/upload/file/pdf/DS1013.pdf),
RevG 24 August 2018, first page, confirms R=right-angle, S=vertical, two
2.54 mm contact rows, recommended 1.02 mm holes and 0.64 mm square contacts.
The former DIM.E=1 code applies only to vertical parts and must not be blindly
carried into the right-angle MPN. Lengths: 33.00 mm for 20 positions and
58.40 mm for 40 positions. R/A side geometry differs from the vertical body.
The maker's family 3 A contact headline is not installed warm-harness approval.

The same 20/40-position DS1016 mating-socket family is the intended interface;
physical mating, key, row order, strain relief and cable continuity remain to
verify. Existing project-defined top-view pad numbers must not be replaced by
a stock numbering assumption. The maker drawing does not number all contacts.

Sources and displayed catalogue prices, not an Indian delivered quote:

- [J8 TME ZL231-20KG](https://www.tme.eu/en/details/zl231-20kg/idc-connectors/connfly/ds1013-20rsib/):
  USD0.39 at quantity2, stock shown; confirm suffix/India delivery at order.
- [J8 full-MPN listing](https://www.rapidonline.com/connfly-ds1013-20rsib-b-0-pin-strip-2-rows-10-pins-row-1-piece-tray-08-7919)
  explicitly states parallel-to-PCB/right-angle.
- [J10 TME ZL231-40KG](https://www.tme.eu/en/details/zl231-40kg/idc-connectors/connfly/ds1013-40rsib-b-0/):
  USD0.78 at quantity1, stock shown. Tax/freight additional; no currency quote assumed.

## Low-cost Indian sample alternatives

Rajiv Electronics Pune lists both as in stock, with courier delivery charges
additional. No exact manufacturer drawing or contact-current rating is supplied
by these pages, so they are sample/procurement candidates rather than accepted
Connfly drop-ins:

- [RCT-195, 20-pin right-angle 2.54 mm IDC box header](https://rajivelectronics.com/product/20-pin-frc-idc-box-header-right-angle-male-10x2-pin-2-54mm):
  INR5.90 including displayed GST.
- [RCT-212, 40-pin right-angle 2.54 mm IDC box header](https://rajivelectronics.com/product/40-pin-frc-idc-box-header-right-angle-male-connector-20x2-pin-2-54mm):
  INR17.70 including displayed GST.

Do not assign these generic seller SKUs to a manufacturer-specific footprint
without dimension/key/row/current evidence. This matters because J8/J10 also
carry power/returns, not only negligible-current signals.

## Migration handoff, not performed

1. Use the horizontal footprint geometry and a matching horizontal 3D model.
   Stock KiCad candidates exist: Connector_IDC:IDC-Header_2x10_P2.54mm_Horizontal
   and IDC-Header_2x20_P2.54mm_Horizontal. They are not yet qualified for these
   exact MPNs or the project's defined pad numbering. Match the actual maker
   body offset, key, pad grid, pin1, holes and board edge before assigning.
2. Preserve every logical pin/net, reference, symbol identity and power allocation.
   Review top, mating and solder views; rotation alone does not prove numbering.
3. Update both MPN fields, datasheets/assembly notes, footprints and 3D models;
   keep the correct 20/40 contact count and existing cable electrical contract.
4. Recheck board-edge position with the plugged-in socket, strain relief,
   ribbon bend and insertion/removal access. A horizontal socket can lower
   stack height while increasing side clearance.
5. Before native edits obtain saved/closed editors and verified backup per
   current policy; then graph/ERC/visual/preservation/DRC checks for the actual
   changed files. Do not count this research as a completed substitution.

Decision for next layout step: recommended Connfly pair, subject to the focused
footprint/mating mapping above. User has not asked to perform the substitution
in this message; native design remains unchanged.
