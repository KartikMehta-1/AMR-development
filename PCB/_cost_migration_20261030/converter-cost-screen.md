# Exact converter recipe cost screen —2026-10-30

Independent read-only reviewer checked the selected power parts at Indian
distributors. These are displayed one-piece catalogue prices, not quotations,
minimum attainable costs, checkout totals or availability guarantees.

| Part | INR/unit | Observed listing | Source |
|---|---:|---|---|
| SRP1770TA-6R8M |351.68|Backorder|[element14](https://in.element14.com/bourns/srp1770ta-6r8m/inductor-6-8uh-19a-20-shielded/dp/2493843)|
| CSD18540Q5B |310.29|Zero stock|[Mouser India](https://www.mouser.in/en/ProductDetail/Texas-Instruments/CSD18540Q5B?qs=NRIcxvoDUteMaKTIEMaARQ%3D%3D)|
| STPS20L60CT |163.39|Stock listed|[DigiKey India](https://www.digikey.in/en/products/detail/stmicroelectronics/STPS20L60CT/1039639)|
| TPS26630RGER |421.17|Zero stock|[Mouser India](https://www.mouser.in/en/ProductDetail/Texas-Instruments/TPS26630RGER?qs=vLWxofP3U2ztcw332RlqMw%3D%3D)|
| Wurth744325330 |413.81|Stock listed|[element14](https://in.element14.com/wurth-elektronik/744325330/inductor-high-current-2-4uh-smd/dp/1636206)|
| TPS56837RPAR |360.47|Catalogue|[DigiKey India](https://www.digikey.in/en/products/detail/texas-instruments/TPS56837RPAR/22107181)|
| GRM32ER71E226KE15L |72.68|Catalogue|[Mouser India](https://www.mouser.in/en/ProductDetail/Murata-Electronics/GRM32ER71E226KE15L?qs=xcCo%252BfWZmQXyfoWprNNimw%3D%3D)|
| GRM32ER71H106KA12L |78.74|Catalogue|[element14](https://in.element14.com/murata/grm32er71h106ka12l/cap-mlc-10uf-x7r-50v-1210/dp/4540397)|
| EEUFR1V102 |152.33|Catalogue|[element14](https://in.element14.com/panasonic/eeufr1v102/cap-alu-elec-1000uf-35vdc-radial/dp/2508152)|
| TNPU080510K0BZEA00 |143.66|Rejected cost basis; substitute under review|[DigiKey India](https://www.digikey.in/en/products/detail/vishay-dale/TNPU080510K0BZEA00/9448856)|

USB observed partial basket with the original TNPU lower resistor:1366.14.
Without that resistor:1222.48. Includes IC, inductor, four output ceramics and
two input ceramics; excludes input bulk and remaining feedback/support parts.

Orin observed partial basket with four original TNPU10k lower resistors:2886.17.
Without those resistors:2311.53. Includes four power parts, carried-forward
LM51551 estimate214.31, three bulk capacitors and five10uF ceramics. Excludes
remaining precision dividers/ILIM, sense resistor and other support.

The old complete-stage allowances600–900USB/1000–1800Orin are unsupported
for this exact quantity1 basket. The coordinator has requested inexpensive
0.1% equivalents to the unnecessarily costly5ppm TNPU selections; preserve
required tolerance, voltage/power and temperature-margin checks. A lower-cost
resistor changes neither package nor circuit values.

No honest whole-board saving is closed until the final exported BOM is priced.
Do not count the full old converter cost as savings while ignoring its new
support/protection circuitry. MOQ, stock, freight and GST remain separate.

## 2026-10-31 resistor selection correction

The engineer replaced all proposed premium TNPU parts with exact Yageo
RT0805BRD07 family0.1%/25ppm/125mW equivalents in the circuit recipe.
The twelve precision resistors now total approximately114 before tax/freight;
the code/value/quantity table is in `converter-design.md`. This avoids adding
roughly1300–1700 of unnecessary resistor cost to the proposed redesign; it is
**not** that amount saved from twelve resistors already on the original board.

OVP upper pair is now150k+2.49k instead of152k+499ohm, an approved1.08mV
nominal threshold change. Temperature drift is included in the recipe's margin
screen. Other expensive power components still require final BOM pricing;
the old complete-stage allowances remain unsupported by the exact basket.

This is sourcing evidence only. No purchase, CAD mutation or physical test.
