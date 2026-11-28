# PCB-A converter placement checkpoint

## Current saved status

USB15 completion, 2026-10-19: MOD3, C56-C64 and R91-R95 placed natively in
the isolated copy, independently reviewed, rendered and promoted by native Save
a Copy. Canonical and reviewed copy are byte-identical SHA256
`5e3944740b7f174465743c245810edac880421d505238a947100397baca89998`.
Preimage `b395e12d0db4fd8280edc26a9886d10adc4a06af24e7df5b84fd2202a82dd9ff`
is retained with all 35 dependency files under
`PCB/_layout_converters_20261018/backup-usb/PCB/`.
All 23 Orin/USB parts are now inside the outline. USB preservation review
confirmed 196 held footprints, board root, pad geometry/nets, units, models and
custom mask/paste data unchanged. Four hidden capacitor field angles normalized
by 180 degrees without changing their contents or appearance. Actual-pose screen:
3150 courtyard comparisons, zero collisions; smallest raw gap 0.157501 mm
(C64/R93). Evidence: `analysis/usb-actual-replay.json`, `usb-front.svg`,
`usb-closeup.png` and `usb-drc.json` in the converter evidence directory.
Native saved-file DRC remains 624 findings: 474 unrouted, 146 library warnings,
four reserved parity findings. Live placement screen has no hard failures;
score 70 reflects eight connectors still away from board edges. This is not
final floorplan or routing acceptance. The working copy was closed; canonical
project and PCB reopened natively. Konnect confirmed exactly one open board,
the canonical path, and its saved SHA256 remained unchanged after reopening.

### Earlier Orin-only checkpoint (superseded status, retained evidence)

2026-10-19: Orin converter block moved inside the existing outline through native
KiCad placement in an isolated dependency-complete copy. Reviewed board promoted
through native Save a Copy to canonical PCB-A. Main and reviewed candidate are
byte-identical SHA256 `b395e12d0db4fd8280edc26a9886d10adc4a06af24e7df5b84fd2202a82dd9ff`.
Preimage SHA256 `91fca0eae38916d0b84685ef82f2624e38182c4b0142fcf20d058309ba145581`.
Canonical: `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb`.
Backup and copy: `PCB/_layout_converters_20261018/{backup-native,copy}/PCB/`.
No schematic, library, circuit, routing or rule changes were made in this block.

## Applied poses (mm, degrees, F.Cu)

| Reference | X | Y | Rotation |
| --- | ---: | ---: | ---: |
| MOD2 | 180.5 | 165.799999 | 0 |
| C50 | 163 | 173.5 | 0 |
| C51 | 174.5 | 175.024999 | 90 |
| C52 | 174.5 | 181.524999 | 90 |
| C53 | 217 | 190 | 0 |
| C54 | 208.5 | 180.024999 | 90 |
| C55 | 208.5 | 187.024999 | 90 |
| R90 | 173.825 | 164 | 0 |

## Evidence

- Save initially blocked by workspace credit review failure; retry on 2026-10-19
  succeeded. Actual live inventory confirmed all eight poses before saving.
- Independent preservation review: only eight allowed footprints changed;
  203 held footprints and board root unchanged. Units/models/attributes,
  local pad geometry/nets and field contents preserved.
- Actual-pose offline screen: 1680 courtyard comparisons, zero overlaps or
  reference/body/pad/silk-envelope collisions, all eight inside outline;
  minimum raw courtyard gap 0.90 mm. See
  `PCB/_layout_converters_20261018/analysis/orin-actual-replay.json`.
- Saved-file native DRC: 624 findings, unchanged baseline: 474 unrouted,
  146 library warnings, four reserved parity items. See
  `PCB/_layout_converters_20261018/orin-drc.json`.
- Export/render inspected: `orin-front.svg` and `orin-closeup.png` in the same
  evidence directory. References and component outlines readable.
- Live placement score still hard-fails because 15 USB block parts remain
  outside the outline. Orin8 no longer appears among outside-outline failures.
- Main hash after native promotion equals reviewed candidate exactly.

## Pending / next action

1. Close working-copy editor, reopen canonical main natively and verify exact
   document identity and persisted Orin8 poses. Copy editor may still be open;
   do not confuse it with main merely because titles match.
2. Move MOD3/C56-C64/R91-R95 using the prepared USB proposal, but first replay
   against accepted actual Orin poses. Use one native writer, copy-first,
   preservation/readback/DRC/render gates and board-only promotion.
3. Review fuse/shunt/branch placement before routing: existing branch distances
   are long. These local converter placements are not overall placement freeze.
4. Close fabricator/stackup/current/thermal/mechanical inputs, then route.

No fabrication or hardware readiness claimed. Board remains unrouted.
