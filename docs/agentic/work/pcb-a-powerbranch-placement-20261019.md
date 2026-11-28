# PCB-A power-branch placement

## Scope and current status

Current saved result: native board-only promotion succeeded on retry. Canonical
and independently reviewed copy are byte-identical SHA256
`9f70c6906a63d69c990b53716a093a3d6cd22bcd0f275447109d936b8943477a`.
Destination was visibly verified as the exact local canonical PCB path before
accepting overwrite. No project/library/settings promotion. Working copy closed;
canonical project and PCB reopened natively. Konnect confirmed exactly one open
board at canonical path; saved hash unchanged9f70c690 and live inventory confirms
all four accepted poses. Earlier blocked-promotion ledger below is historical.

2026-10-19. User approved proceeding with the power-branch floorplan plan.
Primary is sole CAD/UI and shared-document writer. Electrical specialist owns
bounded analysis only; independent preservation/geometry review before promotion.
No schematic, parts, libraries, rules, routing, procurement or hardware changes.
Native GUI placement follows the qualified task-scoped fallback discussed with
the user; known IPC geometry writers remain quarantined for unit-map loss.

Canonical preimage SHA256:
`5e3944740b7f174465743c245810edac880421d505238a947100397baca89998`.
Canonical board: `PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pcb`.
Fresh dependency-complete backup and copy: `PCB/_layout_powerbranches_20261019/`
under `backup/PCB/` and `copy/PCB/`. All 35 files copied from current sources and
each destination hash compared with its source. Source file list reused from
the earlier phase2 manifest, NOT its historical hashes.

## Verified electrical paths

Current live IPC pad queries confirm:

- SYS_BUS_POS -> F6.1; F6.2 -> MOD2.1; MOD2.6 -> RSH3.1;
  RSH3.4 -> J4.1; J4.2 -> shared PACK_NEG.
- SYS_BUS_POS -> F8.1; F8.2 -> MOD3.1/17/18;
  MOD3.5/9/10 -> U9.5/12; U9.6/11 -> RSH4.1;
  RSH4.4 -> J6.1; J6.2 -> shared PACK_NEG.
- Shunt pads2/3 are Kelvin measurements, not load-current/return pads.
- U9 placement must include C30-C32, R42-R49 and Q6 local support;
  moving the protection IC alone is not an accepted branch improvement.

## Execution gates

1. Screen an explicit small branch proposal against actual held geometry,
   including positive and return paths, upstream distribution, connector mating
   direction, fuse extraction and quiet Kelvin escape. No guessed final mechanics.
2. Hold all other footprints; accepted converter placements remain intact unless
   a separately justified batch is needed. Check native lock status before moves.
3. Apply accepted batch only in copy; save and read back actual poses. Compare
   nets, local pads, UUIDs, units, fields/models/custom geometry and held objects.
4. Render and inspect; native DRC compared with624baseline (474unrouted,
   146library warnings and4reserved parity). No fabrication readiness implied.
5. Native board-only promotion requires guarded unchanged main preimage,
   independent GO, byte-identity check and canonical reopen verification.

## First batch saved in working copy

Native moves applied and saved on 2026-10-19. Actual live readback:

| Reference | X mm | Y mm | Rotation |
| --- | ---: | ---: | ---: |
| F6 | 152.08 | 159.6 | 0 |
| F8 | 214.58 | 154.6 | 0 |
| RSH3 | 180.015 | 193.365 | 180 |
| J4 | 159.5 | 182 | 180 |

All four were unlocked in the native properties display. Native grid/anchor
offsets explain small differences from the proposal; verify actual fit instead
of treating requested coordinates as evidence. Proposal and baseline courtyard
replay are under `PCB/_layout_powerbranches_20261019/analysis/`.
First DRC exposed F6/C50 courtyard/silk proximity and J4 reference clipping.
F6 moved up3.5mm and J4 inward3mm/left0.5mm. Corrected save hash:
`9f70c6906a63d69c990b53716a093a3d6cd22bcd0f275447109d936b8943477a`.
Live readback confirms all four actual poses. Corrected native saved-file DRC
returns to624baseline (474unrouted,146librarywarnings,4reservedparity), no new
physical/silk findings. Live placement score70 has no hard failures; eight
connector-center edge deductions remain, not a reason to violate body/text fit.
Rendered `corrected-closeup.png` inspected: four changed references/installed
bodies readable and separated. Independent preservation review GO also covers
the corrected9f70c690 saved version:211FP/638pads/6505uniqueUUIDs;207held and
boardroot exact; nets/units/models/attributes/customlands/fields preserved,
accounting for native serialization order and text-upright/pad-angle behavior.

Promotion attempted but NOT performed: native Save a Copy destination typing
inserted stale clipboard content instead of the requested local path, twice.
No Save/Return submitted that content; dialog cancelled with Escape. Tool-input
path stopped rather than retry-looping or bypassing protected-file rules.
Copy is safely saved9f70c690; main remains5e394474. Next: complete board-only
native promotion with reliable destination entry, compare hashes and reopen
canonical, then complete USB protection/output and Kelvin-monitor placement.
Whole-board placement,
mechanical/thermal/rating qualification and routing remain unfinished.
