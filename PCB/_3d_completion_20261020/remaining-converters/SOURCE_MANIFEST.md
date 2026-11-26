# Remaining converter / eFuse 3D assets — 2026-10-20

Asset-only bounded task for MOD2, MOD3 and U9. No KiCad, CAD, footprint,
model-association, project-settings or native UI mutation. The canonical PCB
still hashes `7561F0D2D5BDDEB650E2F11CBA91835AE45773CA3CCF44D8D584CFF62A8D7828`
at the final read-only check. Other agents/user changes were preserved.

## Acquired MOD3 candidate

Source: [TI TPSM63610EVM official design-files page](https://www.ti.com/tool/TPSM63610EVM),
which directly links [SLVRBM6.ZIP](https://www.ti.com/lit/zip/SLVRBM6).
Normal public download succeeded; no login, account, installer or gated portal
was used. Entire original archive retained.

| File | Bytes | SHA256 |
| --- | ---: | --- |
| `TPSM63610EVM_SLVRBM6.zip` | 4033441 | `18AB70A0BF3283C87F86EA359F08DD906483224FFB882BF54997180DCE9B6405` |
| `IC_TPSM63610RDFR_B3QFN22.STEP` | 1461644 | `A722DE37CFEF44317C53B47831D1F244C4AFF5D689A4CD4E35BFAEBBE221D40D` |
| `ssyz019j.pdf` | 17705 | `90E8EE02956214D92BA6BDF7EDF2E1C921AB1440D71F7135A03429A05E5F2225` |

Exact extraction provenance:

- Archive member `BSR234A.PcbDoc`: 2415616 bytes, SHA256
  `31A10655809FD223BE6B54D350DD599E00B0832C1A098A69E87DB7912E439144`.
- Its OLE `Models/Data` record explicitly names
  `IC_TPSM63610RDFR_B3QFN22.STEP`, embedded model ID
  `{0FFFE32A-E871-4333-A003-C4E46D2A0AE7}`, checksum `-778079921`.
- Corresponding `Models/0` stream: 219317 compressed bytes, SHA256
  `F7178A070E0A1A295F6976653290079F3EB4A02CEDDFC86CD5732787BAD6B32F`.
  Standard zlib decompression yields the retained STEP byte-for-byte; no
  geometry edits, unit conversion, recentering or re-export.
- `Components6/Data` identifies U1 with source description `TPSM63610RDFR`.
- STEP header original path identifies `RDF0022A Texas Instruments`; timestamp
  `2020-10-19T11:08:12+02:00`, author `Karim`, originating system
  `Autodesk Inventor 2015`, preprocessor `ST-DEVELOPER v15.6`.
  This proves manufacturer-distributed provenance and exact package naming;
  original geometry authorship is not independently established.
- Source model record has ROTZ=90 degrees, ROTX/ROTY=0 and DZ=0. These are
  **Altium source placement metadata only**, not approved KiCad transforms.

Checks actually run:

1. Download command PASS:
   `curl.exe --fail --location --max-time 45 https://www.ti.com/lit/zip/SLVRBM6 --output PCB/_3d_completion_20261020/remaining-converters/TPSM63610EVM_SLVRBM6.zip`
2. Python standard-library `zipfile`/`struct` OLE stream read and `zlib`
   decompression PASS, selecting the exact embedded model. No added modules.
3. STEP header/trailer PASS (`ISO-10303-21` / `END-ISO-10303-21`).
   AP214 `AUTOMOTIVE_DESIGN`; `SI_UNIT(.MILLI.,.METRE.)` present.
   29255 entity definitions, 29255 unique IDs, zero unresolved entity references;
   42 `MANIFOLD_SOLID_BREP` records. These are file-structure checks, not kernel
   solid validity or physical-fit evidence.
4. SHA256/byte counts above computed from retained bytes using `hashlib`.
5. Original archive notice extracted unchanged. `pdftotext .../ssyz019j.pdf -`
   inspected its evaluation and important notices.

Terms: retain original archive, STEP header and `ssyz019j.pdf` together.
[TI terms of use](https://www.ti.com/legal/terms-conditions/terms-of-use.html)
and applicable evaluation/design-resource terms apply. No open-source model
license or unrestricted commercial redistribution license was established.
No public publication, procurement release or license conclusion is implied.

Native solid opening, exact body/terminal dimensions against current RDF0022A
drawing, pin-1 identity, footprint origin, rotation, seating height, visual fit
and clearance remain **unverified** and belong to the design owner before
association. Retained model is an exact-named candidate, not accepted fit.

## Native visualization association follow-up

Primary owner subsequently associated MOD3 through native Footprint Properties
on the isolated working board, scale1/rotation0/offset0, then promoted the
strictly model-only result to canonical. Native top/side/tilted previews show
portrait body orientation, seating and terminal-row visual fit. Native bottom
view is occluded by the preview board; independent pin1/thermal-land and exact
tolerance qualification remain open. This is visualization acceptance only,
not a pin-map or manufacturing qualification. Canonical save/readback evidence
and remaining holds are in `docs/agentic/work/pcb-a-3d-completion-20261020.md`.

## Holds retained

| Ref / selected part | New inspected source | Outcome |
| --- | --- | --- |
| MOD2 / TDK I1C2W010A120V-001-R | [Exact DigiKey model listing](https://www.digikey.com/en/models/25281445), [TDK series technical table](https://product.tdk.com/en/search/power/switching-power/dc-dc-converter/tec_data/ps_i1c), [exact TDK part](https://product.tdk.com/en/search/power/switching-power/dc-dc-converter/info?part_no=I1C2W010A120V-001-R) | DigiKey lists `I1C 000 001.STP` but also reports model download failed and vendor-site route. No independently retrievable alternate binary found. Existing official AccessDenied URL was not retried/bypassed. No model retained. TDK table groups -000/-001 together but separates -004/-005 pin-length options; no long-pin substitute accepted. |
| U9 / TPS259480LYWPR, YWP0012A | [TI TPS25948EVM](https://www.ti.com/tool/TPS25948EVM), [TI product](https://www.ti.com/product/TPS25948), [Mouser exact part](https://www.mouser.com/ProductDetail/Texas-Instruments/TPS259480LYWPR?qs=ST9lo4GX8V355NWM8w%2FtHw%3D%3D) | EVM page exposes user guide/certificate but no public design archive. TI product continues to route 12-pin YWP CAD through Ultra Librarian. Mouser uses external ECAD/library-loader workflow. Existing registration/authorization portal hold was not retried, logged into or bypassed. No model retained; no other TPS25948 suffix used as substitute. |

MIKROE Step Down 10 Click was an additional MOD3 lead; its public page links
2D/3D assembly downloads, but a direct page read met a JavaScript/cookie
challenge and stopped. No challenge bypass, alternate cookie state or account
used; no file retained. The independent successful TI EVM route above supersedes
that search lead.

## Context / next handoff

Required AMR context, electrical role and electrical/Konnect skills were read.
`python agent_harness/software/validate_context_memory.py` returned FAIL/exit1
for stale listed PCB/context sources. No snapshot, context or skill rewritten.
Current task packet and selected identity sources were inspected directly;
orientation was not treated as live readiness. Initial `git status` ownership
error was resolved only with command-local
`git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all`;
substantial existing changes observed, no global config edit.

Next owner: primary electrical/design owner can review the acquired MOD3
candidate natively, retaining original notices and checking exact package/fit
before any model-only association. MOD2/U9 remain held for normal authorized
supplier delivery or human-provided exact files. No simulation or hardware
validation was requested or run.
