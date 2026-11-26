# 100 nF capacitor continuation

2026-10-13. Source selection, not a purchase or assembled-capacitance guarantee.
Replace converter C8's nominal Murata selection with **KEMET C0805C104K5RACTU**.
Keep 100 nF, 50 V, X7R, ±10%, 0805; no net, value, footprint or board change.
Future startup detail bypass caps may use this selection; frozen RevB is unchanged.

The [exact manufacturer specsheet](https://yageogroup.com/download/specsheet/C0805C104K5RACTU)
was downloaded and page1 visually inspected: 2±0.2 mm ×1.25±0.2 mm,
height0.78±0.10 mm, tin termination and −55..125°C operating range.
Specsheet generated10/13/2026, four pages; local maker PDF SHA256
fb0da90e05eb21a1ee6794c30f5a0b3055b8543a1ede72ed5228ab32b98f0f6d.
Dimensions fit the existing nominal0805 land; assembler/sample fit still needs
acceptance. Later PDF graphs are typical simulations, not guaranteed limits.

[DigiKey India exact SKU](https://www.digikey.in/en/products/detail/kemet/C0805C104K5RACTU/411169)
lists Part Status Active and cut-tape availability; observed quantity1 ₹17.20.
[Mouser India exact SKU](https://www.mouser.in/en/ProductDetail/KEMET/C0805C104K5RACTU?qs=Pc30aiB8zWUISNb2Qeyxfw%3D%3D)
lists stock and quantity1 ₹12.11. These are dated catalog observations, not
inventory reservations, manufacturer lifecycle commitments or landed costs.
Do not accidentally order full-reel C0805C104K5RAC when prototype cut tape is wanted.
No supplier login, cart, inquiry or order was made.

This removes the known Murata lifecycle warning from the converter's selected
C8 entry only. Effective capacitance at bias/temperature, aging, assembled ESR/
stability and process acceptance remain open; no protection accuracy/POR hold
is closed by changing this bypass-capacitor MPN.
