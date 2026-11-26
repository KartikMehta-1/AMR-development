# MOD3 output-capacitor simplification — 2026-11-02

Implemented in canonical `09_usb_converter.kicad_sch` through Konnect only.
User authorized simplification; parent supplied a verified62-file backup and
saved-source baseline. Parent owns all PCB/model/shared-document changes.

## Selection basis

[TI TPS56837 datasheet](https://www.ti.com/lit/ds/symlink/tps56837.pdf),
SLVSGM3B RevB January2024, verified online2026-11-02 and against existing local
`PCB/_cost_migration_20261030/evidence/tps56837.pdf`:

- Figure7-1, printedpage17, populates two output ceramics; three extra positions
  are DNP. Table7-2, page19, uses a two-capacitor typical bank at5V/500kHz,
  with3.3uH,73.2k/10k divider and150pF feed-forward.
- Section7.2.2.3, page20, identifies the exact Murata GRM32ER71E226KE15L pair
  and approximately35uF effective capacitance at5V. This is a typical DC-bias
  reference, not a guaranteed worst-case value.
- Figures7-10 through7-13, page22, show manufacturer load-step examples
  including0→8A. They support a prototype starting point, not validation of
  this robot's wiring, thermal state, U9 or actual USB loads.

Visual source evidence: `ti-page-17.png`, `ti-page-19.png`, `ti-page-22.png`.

## Actual changes

- Retained C59/C60, each22uF25V Murata GRM32ER71E226KE15L, existing1210
  footprints. Nominal bank44uF, reduced from88uF.
- Removed C61/C62 and their four vertical branch wires. Shortened shared
  return wire to end at C60; removed obsolete junction dots and temporary
  duplicate dots. No orphan cap stubs remain.
- Added a concise two-capacitor note describing nominal versus typical
  effective capacitance and pending transient checks. The original page had
  no four-capacitor/88uF text to replace.
- Shifted R95's value text3.81mm left to separate it from C63's value. No
  component positions, field contents, footprints, identities or values changed
  for any retained component.
- C56 input bulk, C57/C58 input ceramics, C65 input HF, C63 bootstrap,
  C64 feed-forward and C66 soft-start remain unchanged. U9/C32 controlled
  startup, RSH4 and protection settings are unchanged. U9's startup slew helps
  charging behavior but does not remove normal USB load-step requirements.

Analytical screen using the unchanged4.992V/3.3uH/500kHz design at14.6V input:
approximately1.991App inductor ripple and0.575A total output-bank ripple RMS.
Using35uF typical effective capacitance gives approximately14.2mVpp ideal
capacitive ripple, excluding ESR/ESL and layout. These are calculations, not
measured ripple or worst-case capacitance/temperature qualification.

## Verification and limits

`verify_caps.py` PASS: full root221components/149nets; every retained component
record and every retained pin/net assignment exactly matches baseline. C61/C62
are the sole removed components. Retained capacitor MPNs/footprints and U9/
PGND endpoints explicitly checked. Root `after-erc.json`:0errors/0warnings.

Fresh `after.pdf` and `after.png` full page reviewed; `output-detail.png` and
`bootstrap-detail.png` close views reviewed. No clipping, obsolete junctions or
new symbol/text overlap remains; existing R95/C63 text collision is resolved.

Context validator reports stale source snapshots; current source was inspected
instead of rewriting memory hashes. `git status` required a command-scoped
safe.directory override due differing Windows account ownership; no global
configuration changed. No hardware, simulation, procurement or manufacturing
release performed. Physical USB transient/OVLO, cable, hot-current and thermal
qualification remain pending. PCB transfer and3D models are parent handoffs.
