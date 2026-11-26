# U9 follow-up sourcing — 2026-10-20

Asset-only search for exact selected TPS259480LYWPR / TI YWP0012A. No KiCad,
UI, electrical, footprint, board or settings edits. No model binary acquired.

## New evidence

- Exact-part legacy TI WEBENCH CAD page normal GET:
  https://webench.ti.com/cad/cad.cgi?partno=TPS259480LYWPR
  Normal sandbox request failed before network connection with a socket
  permission error. The approved `require_escalated` public-page request
  succeeded (HTTP200) and explicitly said it has no symbol model for this
  requested device. It supplied no STEP link. No bypass, account or form action.
- TI TPS25948EVM and TPS25751EVM official pages were checked for normal public
  design archives. Neither inspected page exposed an IC STEP archive. Product
  user guides/certificates and configuration software are not 3D assets.
  https://www.ti.com/tool/TPS25948EVM
  https://www.ti.com/tool/TPS25751EVM
- TI's E2E response routes CAD to Ultra Librarian:
  https://e2e.ti.com/support/power-management-group/power-management/f/power-management-forum/1469537/tps25948-tps259480aywpr
  That discussion concerns the A variant; it does not prove a usable model of
  the selected L variant. Public Ultra Librarian A-part listing explicitly
  reports no 3D model, despite symbol/footprint availability:
  https://app.ultralibrarian.com/details/1F9F7AD1-6C25-11EE-9288-0AE0A3B49DB5/Texas-Instruments/TPS259480AYWPR
- Exact L-part Arrow listing advertises CAD but redirects to Ultra Librarian,
  not an independently hosted STEP binary:
  https://www.arrow.com/en/products/tps259480lywpr/texas-instruments.html
- Public search found Modularis power-board documentation using TPS259480,
  but no accessible source model file or applicable license was established.
  A project's use of the chip is not permission to reuse its CAD assets.
  https://modularis.readthedocs.io/en/latest/electrical/power/power.html
- Wurth's TPS25948EVM reference listing has CAD downloads for Wurth passives,
  not a retrieved TPS259480 package model; those were not substituted:
  https://www.we-online.com/en/components/icref/texas-instruments/TPS25948-TPS25948EVM-Other

No login/registration, model request, consent, installer or access-challenge
action was taken. No exact-name, different-suffix or generic model was silently
associated. U9 remains a real PCB footprint without a 3D association. An exact
supplier file or separately scoped, clearly labeled dimensioned envelope is
needed; this pass does not qualify its electrical design or physical package.
