# Remaining PCB-A component models — 2026-10-20

Continuation asset search only; assigned directory is this folder. No KiCad,
native CAD, UI, settings, tools or shared documents changed. **No model binary
retrieved.** This folder contains only this manifest. No failed response retained
as geometry; no same-size substitutes accepted.

## Exact selection and current source identity

`PCB_A_COMPONENT_CLOSURE.md` selects L4 **SRP1265A-330M** and RSH1
**CSS4J-4026R-1L00F**. Relay selections remain K1 **ACB36101 /
CB1a-T-P-12V**, K3/K5 **ACP331 / CP1a-12V**. Current selection-source SHA256:

| Source | SHA256 |
| --- | --- |
| `PCB/PCB_A_COMPONENT_CLOSURE.md` | `84502764BD4BC05AF3E94F08E16FB821C7AD268B4DC03FF482B2CCCCA18ED911` |
| `PCB/PCB_A_PHYSICAL_PIN_MAPS.md` | `27C7C0251ED9F0EE7871373F972E90C5ED44D506FCBA628F0C2C57713DBE4188` |
| `PCB/PCB_A_INDIA_PARTS_SELECTION.md` | `8D4F3E93C42EA52C1AB3C78AAE7A833736BD1B4FC355E0796F88BBDCE5F68D47` |

## Alternate public routes inspected

| Part | New evidence / source | Result and terms |
| --- | --- | --- |
| L4 SRP1265A | [Kynix SRP1265A-100M page](https://www.kynix.com/productdetails/9783807/bournsinc/srp1265a100m.html) lists `SRP1265A.stp` under **Mfg CAD Models**. | Cached public page establishes a family-file lead; the download link did not resolve in web inspection. Normal direct page retrieval hit Cloudflare JavaScript/cookie challenge. Stopped; no bypass. No geometry/license verified. |
| L4 SRP1265A | [JAK SRP1265A-220M page](https://www.jakelectronics.com/productdetail/bournsinc-srp1265a220m-2846450) lists `SRP1265A.stp` under **Mfg CAD Models**. Visible link points to malformed host `www.jakelectronics.comr/mfgcadmodels/srp1265a-5r6mbourns-inc--203.stp`. | Correcting only the malformed host to the same distributor's `.com` produced HTTP403 on a normal GET. Stopped; no binary retained. Family provenance is a distributor assertion; exact lead-frame variant not verified. |
| L4 SRP1265A | [DigiKey model listing](https://www.digikey.com/en/models/4876640) names `SRP1265A.stp`; other family listings agree. | Public indexed listing is a useful file lead, not acquired geometry. Earlier direct US model-page access returned403; not retried. Indexed templates include both availability and download-failure messages, so neither proves current download success. DigiKey has its own CAD Model Agreement; no open redistribution license established. |
| RSH1 CSS4J-4026R-1L00F | [Exact DigiKey model listing](https://www.digikey.co.uk/en/models/6023761), [exact Arrow product](https://www.arrow.com/en/products/css4j-4026r-1l00f/bourns.html). | Indexed DigiKey model page contains contradictory generic availability/failure states, no proven direct file. Arrow points to Ultra Librarian; prior account-only hold retained. No download/account route pursued. |
| RSH1 family | [SnapMagic CSS4J-4026R-1L00FE](https://www.snapeda.com/parts/CSS4J-4026R-1L00FE/Bourns/view-part/). | Indexed page says preview not available / request a model; not treated as a downloadable proven STEP. This is a packaging suffix variant, not an accepted substitute. |
| K1 ACB36101 | [SnapMagic CB1A-T-P-12V page](https://www.snapeda.com/parts/CB1A-T-P-12V/Panasonic/view-part/). | Indexed page says preview not available / request a 3D model; no proven file. Mixed MAT/Panasonic presentation further limits provenance. No account/model-creation request submitted. |
| K3/K5 ACP331 | [Panasonic North America exact CP1a-12V page](https://na.industrial.panasonic.com/products/relays-contactors/mechanical-power-relays/series/2874/model/3092). | Exact identity, PCB terminal and Form-A specifications; direct 3D asset not found among public resources. Prior Europe2D-DXF and registered SamacSys/SnapEDA routes remain as recorded in the earlier manifest. |

Prior Bourns HTTP403 STEP endpoint and account-only CAD routes were not retried.
No public open-source repository with proven exact/family STEP was found in
bounded GitHub/web searches. This is a search result, not proof no such model
exists. Public grep.app search returned a security checkpoint and was stopped.

## Local checks and handoff

- `rg --files` over `PCB`, `CAD` and `C:/Users/Kartik/Downloads`, filtered for
  `srp1265`, `css4j`, `acp331`, `acb36101`, `cp1a`, `cb1a`, `bourns` with
  STEP/STP/WRL/IGS/ZIP extensions: no exact named local model found.
- `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all -- PCB/_3d_completion_20261020/remaining-components/`
  succeeded before writes; no existing files in this new assigned directory.
- `python agent_harness/software/validate_context_memory.py`: exit1, listed
  PCB source snapshots stale. No context or snapshot edits. Exact task selection
  sources above inspected and hashed directly.
- Data download attempted once at corrected JAK public path using
  `curl.exe -f -L --max-time 20 ... -o .../SRP1265A-distributor.stp`:
  HTTP403, no file retained. No code downloaded or executed.

Native design owner may follow the public DigiKey guest-download workflow in an
authorized browser session, if ordinarily available, or obtain exact files from
the human/manufacturer. Current worker has no UI write authority. All model
file sizes, geometry hashes, license suitability, terminal/body dimensions,
family compatibility and footprint origin/orientation/height remain **HOLD**.
SRP1265A has lead-frame/non-lead-frame variants; selected330M cannot be qualified
by filename alone. CSS4J body height must come from the selected maker drawing,
not conflicting distributor headline fields. No model association is authorized
by this source manifest alone.
