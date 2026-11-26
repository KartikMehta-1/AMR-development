# PCB-A large-model sourcing — 2026-10-20

Bounded asset search only. No KiCad/CAD model associations or geometry changed.
No model binary was successfully retrieved; this directory contains this manifest
only. All origins, orientations, scale, pin alignment and installed envelopes
remain **unverified**. No substitute geometry accepted.

| References / selected part | Proven primary source / result | Filename and bytes | Provenance / terms |
| --- | --- | --- | --- |
| RSH1 / Bourns CSS4J-4026 family | [Manufacturer design-file listing](https://bourns.com/resources/design-tools/engineering-files-list?folder=CSS4J-4026) explicitly links [CSS4J-4026.stp](https://bourns.com/engineering/CSS4J-4026/CSS4J-4026.stp). Direct GET returned HTTP 403; stopped. | Expected `CSS4J-4026.stp`; no local file/size/hash. | Manufacturer-published family model, not exact resistance-suffix qualification. Bourns page says all rights reserved; no open redistribution license established. |
| L4 / Bourns SRP1265A | [Manufacturer design-files index](https://www.bourns.com/resources/design-tools/design-files?product=magnetic_products_power_inductors_aecq200_compliant) lists SRP1265A. Product/detail and family listing did not yield a directly retrievable model URL in this pass. No additional Bourns binary request after the 403 above. | None retrieved. | Manufacturer source route; model license and exact terminal variant not established. |
| MOD3 / TI TPSM63610RDFR | [Exact TI part](https://www.ti.com/product/TPSM63610/part-details/TPSM63610RDFR), [TI product CAD section](https://www.ti.com/product/TPSM63610) maps B3QFN RDF / 22 pins to Ultra Librarian. No direct STEP URL established. | None retrieved. | TI-sponsored third-party CAD route; not assumed manufacturer-authored geometry. |
| U9 / TI TPS259480LYWPR | [TI TPS25948 CAD section](https://www.ti.com/product/TPS25948) maps POWERWCSP YWP / 12 pins to [TI Ultra Librarian portal](https://vendor.ultralibrarian.com/TI/embedded/?gpn=TPS25948&package=YWP&pin=12). Portal states registration/authorization and third-party cookies are required for downloads. No account/consent/browser changes made. | None retrieved. | Portal terms restrict use to electronics CAD/design and require authorized access. No direct file provenance or exact suffix qualification established. |
| K3,K5 / Panasonic ACP331 | [Exact manufacturer page](https://industry.panasonic.com/global/en/products/control/relay/vehicle/number/acp331); [Europe exact product page](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v) offers direct 2D DXF, then SamacSys/SnapEDA CAD routes requiring free accounts. Global CAD center yielded a dynamic download shell. No direct manufacturer STEP/WRL established. | None retrieved. | Manufacturer exact identity confirmed; third-party CAD is explicitly external/reference data. Existing 2D DXF is not a STEP substitute. |
| K1 / Panasonic ACB36101 | [Exact manufacturer page](https://industry.panasonic.com/global/en/products/control/relay/vehicle/number/acb36101) confirms CB1a-T-P-12V / PCB terminals / 1 Form A. Direct STEP/WRL URL not established. | None retrieved. | Manufacturer exact identity only; no model license established. |
| J8 / Molex 90130-1120 | [Exact manufacturer page](https://www.molex.com/en-us/products/part-detail/901301120) confirms 20 circuits, vertical shrouded dual row, 2.54 mm. Page reports limited information. A HEAD request to candidate legacy URL `https://www.molex.com/pdm_docs/stp/901301120_stp.zip` timed out after 20 s, with zero bytes; that endpoint is **not proven** by a live manufacturer link. | None retrieved. | Exact identity confirmed; legacy candidate URL unproven; no redistribution license established. |
| J10 / Molex 90130-1140 | [Manufacturer series chart](https://www.molex.com/en-us/products/series-chart/90130); selected MPN recorded in current project selection. No exact live model URL established. | None retrieved. | No downloaded geometry/provenance/license. |
| J2,F1 / Phoenix 1720796 | [Exact manufacturer page](https://www.phoenixcontact.com/en-us/products/pcb-header-pc-5-2-gf-762-1720796) confirms PC 5/2-GF-7,62, two potentials and three solder pins per potential. No direct STEP/WRL URL surfaced in the public page in this pass. | None retrieved. | Exact identity confirmed. F1 is the board's external-fuse-loop Phoenix connector footprint, not a fuse-body model. No model license established. |
| MOD2 / TDK I1C2W010A120V-001-R | Existing task record reports official `i1c_000_001.stp` retrieval returned Access Denied. Not retried or bypassed. | None retrieved. | Existing access-denied hold retained; no geometry accepted. |

## Checks and limits

- Read `PCB/audit-3d-models.cjs` and queried its saved-board groups. All listed
  references have zero model associations in that readback. F1's footprint is
  `AMR_Power:F1_External_Positive_Fuse_Loop_Phoenix1720796_6Leg_DRAFT`.
- Filename inventory searched both installed official KiCad 9 and 10 model roots
  for `90130`, `SRP12`, `CSS4`, `CP1a`, `CB1a`, `259480`, `RDF`, `YWP` and
  `PC_5...2...7.62`; no matching exact named stock file found. This is a filename
  search, not proof that no compatible package model exists anywhere.
- One guessed exact-name official KiCad GitLab candidate,
  `Inductor_SMD.3dshapes/L_Bourns_SRP1265A.step`, returned HTTP 404. Not retained.
- `python agent_harness/software/validate_context_memory.py` returned exit 1:
  stale listed PCB sources. No hashes or context files rewritten. The current
  task audit and parts-selection document were inspected directly.
- Initial `git status --short --untracked-files=all` hit Windows ownership
  mismatch. Read-only retry with command-local
  `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all`
  succeeded and showed substantial existing changes. No global Git settings changed.
- `curl.exe --fail -L --max-time 30 https://bourns.com/engineering/CSS4J-4026/CSS4J-4026.stp -o PCB/_3d_completion_20261020/sourced-assets/CSS4J-4026.stp`
  returned HTTP 403. Failed response body was not saved as a CAD model.

Next handoff: design owner can use the proven Bourns link through an authorized
supplier access route or request the exact model from the human. TI/Panasonic
portal models need their normal authorized account workflow before acquisition.
Any later file still requires exact package/terminal checks and native
footprint-origin/alignment review before association. MOD1's local XH-M401 model
and unrelated same-size parts remain unqualified substitutes.
