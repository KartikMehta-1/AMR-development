# Startup-detail source and India catalog evidence

2026-10-13 retrieval; engineering selections only, NOT a purchase BOM or quote.
Search/indexed/catalog responses may be cached and disagree on stock/price.
Use maker data for the electrical design; reconfirm exact packaging and stock
at procurement. No account, cart, order or supplier contact was used.

| Local part | Exact nominal SKU/source | India catalog observation |
| --- | --- | --- |
| Supervisor U4 | [TI TLV803EA24DCKR](https://www.ti.com/product/TLV803E/part-details/TLV803EA24DCKR) | [Mouser India TLV803E index](https://www.mouser.in/en/c/semiconductors/power-management-ics/supervisory-circuits/?m=Texas+Instruments&series=TLV803E) search includes exactSKU, cut-tapeMOQ1; direct index fetch failed, so no live SKU stock confirmation |
| Buffer U5 | [Nexperia maker sheet](https://assets.nexperia.com/documents/data-sheet/74AUP1G07.pdf),74AUP1G07GW,125 | [element14 India2164662](https://in.element14.com/nexperia/74aup1g07gw-125/ic-buff-dvr-low-pwr-n-inv-tssop5/dp/2164662), exactSKU; retrieved cached page shows UK-stock605,MOQ5/multiple5,₹22.66 at5. Lead's earlier index showed different stock/price; neither is a reservation |
| R15 | CRCW0805150KFKEA150k1%100ppm/K0805, [maker code table](https://www.vishay.com/docs/20035/dcrcwe3.pdf) | [element141469876](https://in.element14.com/vishay/crcw0805150kfkea/res-150k-1-0-125w-0805-thick-film/dp/1469876), exactSKU cut-tape entry, MOQ10/multiple10 in index |
| R16 | CRCW0805220KFKEA220k1%100ppm/K0805, same maker family/code | India category index lists1469653 but mixed adjacent-product columns; exact page fetch failed. Do NOT use category specs or assume live stock; nominal maker selection only |
| C1/C2 | C0805C104K5RACTU | [Exact KEMET/capacitor selection evidence](capacitor_selection.md), India catalog observations recorded separately |

## Saved maker assets

- `tlv803e-maker.pdf`: SHA2568c0e1447e9f5edfc933912d7f30d3a11867d052b43b3ff75e45309aa461a651b;
  actual saved52-page file, main textRevJ. Page4 pin drawing inspected.
- `74aup1g07-maker.pdf`: SHA256cc2424e4dd29e30417efa253acc1cfd9e5e367246055ec0e57251628ad405667;
  Rev12.1,19pages. Page3 pin drawing/truth table inspected.
- Capacitor maker asset SHA and generated-date evidence are in the cap note.

KiCad nominal top-view pad ordering was compared to the maker pin drawings:
SC70-3 has left-upper1GND,left-lower2RESET,right3VDD; TSSOP5 has left-upper1NC,
left-middle2A,left-lower3GND,right-lower4Y,right-upper5VCC. Nominal pin ordering
is checked, not solder-land/body/assembly qualification. No new footprint
library or guard board is created.

## Narrow manufacturer clarification needed — draft only, not sent

For74AUP1G07GW,125, can maximum POSITIVE output current be bounded≤5.376µA
overA=0..VCC and VCC0.7..1.7V at−40..125°C with output near0.3V? Published
IOZ is measured with HIGH A; below0.8V is outside normal operation. We need
an actual bound or a qualified alternative, not an inference from OD topology.
ForTLV803EA24DCKR, confirm released-output leakage at actualVDD/pull-up2.5V
and positive output-current behavior below0.7V; the6V/350nA row cannot silently
certify those states. No acceptable answer is assumed and no query was sent.

These gaps block protection freeze/main integration, not other unrelated source
design work. Do not treat an India catalog listing as electrical qualification.
