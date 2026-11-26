# Read-only branch placement proposal, 2026-10-19

Target preimage canonical SHA256 `5e3944740b7f174465743c245810edac880421d505238a947100397baca89998`.
Analysis only; no CAD writes. Actual current211poses from Konnect IPC; reused
local courtyard geometry from `PCB/_layout_phase1_20261017/native-main-reopened.json`.
The previous converter checkpoint confirms no library/local-geometry changes.

## Proposed first batch

| Ref | X mm | Y mm | Rotation deg |
| --- | ---: | ---: | ---: |
| F6 | 152 | 163 | 0 |
| F8 | 214 | 155 | 0 |
| RSH3 | 180 | 193 | 180 |
| J4 | 160 | 185 | 180 |

All other207footprints held. No copper, rules, circuit or library changes.
Courtyard replay: zero conflicts with0.35mm extra pair margin; minimum rawgap
1.38mm RSH3/MOD2. All four courtyards inside20..260×20..200mm outline.
J4 mouth faces bottom edge with1.4mm courtyard-to-edge gap. Its mating/strain
relief envelope and enclosure access remain provisional, not mechanically qualified.
Fuses stay upright serviceable from above; do not position mounting ribs over them.

## Actual power graph

- SYS source RSH1.4=(73.85,98.625), not K1direct. K1.87 feeds RSH1.1 first.
- F6.1 SYS -> F6.2 ORIN_CONV_FUSED_POS -> MOD2.1.
- MOD2.6 ORIN_CONV_OUT_POS -> RSH3.1 -> RSH3.4 ORIN_PWR_POS -> J4.1.
- F8.1 SYS -> F8.2 USB_AUX_FUSED_POS -> MOD3.1/17/18.
- MOD3.5/9/10 USB_5V -> U9.5/12 -> U9.6/11 HUB_SWITCH_OUT_POS -> RSH4.1 -> RSH4.4 HUB_5V_PROT -> J6.1.
- J4.2/J6.2 and converter power returns share PACK_NEG. Shunt2/3 are Kelvin-only.

Straight-line singlepad proxies (not routed length, width, loss or thermal qualification):
Orin SYS-to-fuse42.73→101.25mm; fuse-to-converter119.55→24.20mm.
Combined Orin input162.28→125.45mm despite longer sourceleg.
Orin converter-to-shunt99.36→19.35mm; shunt-to-J4 120.23→14.09mm.
USB SYS-to-fuse79.39→151.06mm; fuse-to-converter118.24→16.11mm;
combined197.64→167.17mm. SharedSYS trunk routing may improve these allocations;
fuse location is not a freeze of trunk copper or mechanical service access.

## Required verification after native moves

Actual IPC pose readback, saved preservation compare, native DRC, rendered
reference/body/pad checks, connector mouth/mating review and exactmain promotion.
The offline check covers courtyards, not reference-field clipping or whole routing
corridors. Prefer independently replaying observed poses, not assumingrequested.

## Next useful blocks

Move complete U9/R42-R49/C30-C32/Q6 with RSH4 and J6, rather than U9alone.
Then place U7 and its Kelvin filters near RSH3, U8/filters near RSH4;
avoid long sense loops and switching nodes. Current U7/U8 positions are staging.
Do not declare any high-current path qualified before return corridor,
accepted current/drop/temperature inputs, actual stackup and copper sizing.
