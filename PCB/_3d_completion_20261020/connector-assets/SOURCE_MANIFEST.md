# Connector model sourcing — 2026-10-20

Asset-only task for J1/J3/J4/J6/J9. No protected KiCad files, native CAD,
UI, global settings, libraries or model associations were changed. After the
primary coordinator expanded scope to public established open-source hardware
repositories, two exact-name STEP candidates were retrieved from mjbots/moteus.
Manufacturer authorship, mechanical fit and pin alignment remain unverified.

## Retrieved candidates (not accepted models)

Repository revision: `8f747f4ac448d117c1390b77ca2d80c27e751a56`.
Retrieval date: 2026-10-20. Files are unmodified download bytes.

| Ref / file | Pinned source | Bytes | SHA256 |
| --- | --- | --- | --- |
| J4 / `XT30PW-M.step` | [mjbots/moteus hw/x1/3d/XT30PW-M.step](https://raw.githubusercontent.com/mjbots/moteus/8f747f4ac448d117c1390b77ca2d80c27e751a56/hw/x1/3d/XT30PW-M.step) | 734191 | `07FEEEF65874564B2BEA27CF7E6E8FF5AAAD157E80C07D0404778B874427112E` |
| J1 / `XT60PW-M.step` | [mjbots/moteus hw/x1/3d/XT60PW-M.step](https://raw.githubusercontent.com/mjbots/moteus/8f747f4ac448d117c1390b77ca2d80c27e751a56/hw/x1/3d/XT60PW-M.step) | 532348 | `400DF5CEF1D84542395E0E8BB85782D2437467BCCC672224FE08AD39185DF964` |

Attribution: mjbots/moteus open-source hardware repository, published by mjbots
Robotic Systems LLC and contributors. The [repository README](https://github.com/mjbots/moteus/blob/8f747f4ac448d117c1390b77ca2d80c27e751a56/README.md)
states all contained files are Apache 2.0 unless otherwise noted. Retained
`LICENSE.mjbots-moteus.txt` (11357 bytes; SHA256
`C71D239DF91726FC519C6EB72D318EC65820627232B2F796219E87DCF35D0AB4`).
Repository tree check found only the root LICENSE among relevant license/notice
files outside software subtrees. Model headers have blank author/organization
fields; no model-specific copyright/license notice was found. This establishes
the repository's stated license, not original AMASS authorship or independent
clearance of any upstream third-party rights.

Checks: both files begin `ISO-10303-21;`, end `END-ISO-10303-21;`, declare STEP
AP214 and millimetre length units, and contain seven `MANIFOLD_SOLID_BREP`
entities each. XT30 header names `XT30PW-M.STEP`, timestamp 2021-11-02,
SolidWorks 2017; XT60 names `XT60PW-M.STEP`, timestamp 2023-03-01, SolidWorks
2021. These are format/content observations, not successful CAD import evidence.

`git hash-object --no-filters` matched the upstream Git API blobs exactly:
XT30 `b1583c9ad5321441075d8c4b3873b992498cc5ce`; XT60
`f6b492dfb1a390f5887efdbeac6b0f35cdd99e2b`. Default `git hash-object` applies
local line-ending filters; use `--no-filters` for original-byte verification.

Origin/orientation: UNVERIFIED. The upstream `hw/x1/moteus.pretty` footprints
were inspected read-only and contain no model association/transforms. Their
origin is not evidence for PCB-A alignment; do not copy its pad numbers or
geometry. Main owner must import and inspect horizontal body, both electrical
terminals, supports, scale, pin identity, mounting plane and courtyard envelope
against the exact PCB-A footprint. Do not accept on filename alone.

## Official KiCad catalog result

Read the public GitLab repository API for `kicad/libraries/kicad-packages3D`,
`ref=master`, `per_page=100`, on 2026-10-20:

- [Connector_Molex catalog](https://gitlab.com/api/v4/projects/kicad%2Flibraries%2Fkicad-packages3D/repository/tree?path=Connector_Molex.3dshapes&per_page=100&ref=master)
  returned 90 entries including CREDITS.md. Models cover KK-254, PicoBlade,
  Picoflex and SlimStack. No 43650/Micro-Fit or 5566/5569/Mini-Fit model appeared.
- [Connector_AMASS catalog](https://gitlab.com/api/v4/projects/kicad%2Flibraries%2Fkicad-packages3D/repository/tree?path=Connector_AMASS.3dshapes&per_page=100&ref=master)
  returned only XT60-F and XT60-M vertical STEP files. These do not establish
  a horizontal XT60PW substitute and were not downloaded.

## Exact sources and retrieval outcome

| Ref | Exact identity / primary source | Result |
| --- | --- | --- |
| J1 | [AMASS XT60PW-F/M official page](https://www.china-amass.com/biao/289.html) identifies the horizontal two-pin board connector. | Public page shows drawings pending upload; no direct STEP/WRL link established. No vertical substitute downloaded. |
| J4 | [AMASS XT30PW-F/M official page](https://www.china-amass.com/biao/273.html) identifies the horizontal two-pin board connector. | Public page shows drawings pending upload; no direct STEP/WRL link established. Do not substitute the separate XT30PW(2+2)-M model. |
| J3 | [Molex 436500215 exact page](https://www.molex.com/en-us/products/part-detail/436500215) confirms vertical, single row, two circuits and 3.00 mm pitch. | Legacy candidate `https://www.molex.com/pdm_docs/stp/0436500215_stp.zip` timed out locally after 12 seconds with zero bytes. Candidate modern `3dcadmodels/436/43650/0436500215_stp.zip` was not proven by a live link and was not downloaded. |
| J6 | [Molex 39281023 exact page](https://www.molex.com/en-us/products/part-detail/39281023); manufacturer search result identifies Engineering/Old PN 5566-02A. [Distributor document index](https://www.mouser.in/en/ProductDetail/Molex/39-28-1023?qs=LQQHZ4xw2XBykFU0jRHvlQ%3D%3D) links the manufacturer's [039281023_stp.zip](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/392/3928/039281023_stp.zip). | Web fetch recognized `application/zip`, which establishes a real archive endpoint but did not expose its bytes. Local curl GET timed out after 25 seconds with zero bytes; Invoke-WebRequest timed out after 20 seconds. No local archive retained. |
| J9 | [Molex 39301080 exact page](https://www.molex.com/en-us/products/part-detail/39301080) confirms 8 circuits/right-angle/4.20 mm. [Manufacturer drawing](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/salesdrawingpdf/556/5569/026013144_sd.pdf?inline=) maps 39-30-1080 to 5569-08A2. | No proven direct model download link established. 39-30-0080 is the -210 material variant, not the exact 5569-08A2 material identity. A filename-based `3dcadmodels/393/3930/039301080_stp.zip` candidate was inaccessible through web and remains unproven. |

## Checks and limits

- Canonical board SHA256 before this work matched task input:
  `024193175BD25FF36D7390F7F97B2FBAA80B3B15120933BF528438B9EA46D674`.
- `git status --short --untracked-files=all` hit Windows ownership mismatch;
  command-local `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all`
  succeeded and showed substantial existing changes. No global Git config changed.
- `python agent_harness/software/validate_context_memory.py` returned FAIL for
  stale listed source snapshots. Current electrical role/skill, context, connector
  plan/control architecture/build-log checkpoint and task board identity were
  inspected. No snapshot or role context rewritten.
- No ERC/DRC, CAD import, native visual alignment, simulation or hardware check
  was performed by this asset worker.
- No Bourns/TDK denial retries, account/login/consent actions or access bypasses.
- Third-party downloads above were made only after the primary coordinator's
  explicit scope expansion. Original manufacturer authorship remains unknown.
- Final canonical board SHA256 still matched the initial task input.

Next handoff: primary owner can qualify the two retrieved STEP candidates in
native CAD before any association. J3/J6/J9 remain unresolved. Retain the proven
J6 link for a future ordinary authorized manufacturer transfer; no further
failed-transfer retries are part of this task. No model acceptance is implied.
