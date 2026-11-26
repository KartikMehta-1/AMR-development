# PCB-A missing 3D models — thorough follow-up, 2026-10-20

Update2026-10-21: user approved simplified drawing-derived models. Nine original
WRLs for ten footprints have now been generated, checked and associated on the
saved/reopened canonical board.191modeled footprints, zero broken links;
only20bare test points bodyless. Board33DC5E0D...4A03B43; no non-model changes.
See the [current provisional packet](provisional/README.md) for accepted native
state, filenames, geometric checks and limitations. Search-only statements below
are retained as the historical supplier-search record, not the current task status.

Requested scope: investigate J8/J10 more thoroughly and include all remaining
missing bodies. Three independent asset searches plus coordinator U9 search;
one CAD owner, but **no KiCad mutation in this pass**. Existing components
remain in the schematic and PCB; absence of a 3D body is not an omitted part.

## Result by footprint

| References | Exact selection | Search outcome / remaining gate |
| --- | --- | --- |
| J8 | Molex90130-1120,20positions | Exact modern manufacturer ZIP link proven through distributor link; approved normal transfers timed out. No model bytes acquired. |
| J10 | Molex90130-1140,40positions | Exact modern manufacturer ZIP link proven; transfer timed out. No model bytes acquired. |
| J3 | Molex43650-0215 | Modern manufacturer ZIP link proven but timeout; prior third-party candidate retains rights hold. Old library model link remains broken. |
| MOD2 | TDKI1C2W010A120V-001-R | Manufacturer/distributor leads did not supply a usable model; exact suffix and pin length must be preserved. |
| RSH1 | BournsCSS4J-4026R-1L00F | Real L500F-family STEP recovered from TI reference design, but it is NOT the selected1L00F. Hmax3.04mm versus2.70mm and restricted source terms; do not associate as exact or silently reuse. |
| L4 | BournsSRP1265A-330M | Manufacturer series STEP link found, normal download HTTP403. Other design archive contains the family circuit but not an embedded inductor model. Lead-frame/package variant still matters. |
| K1 | PanasonicCB1a-T-P-12V/ACB36101 | Exact public manufacturer CAD listing contains only2D; no3D/Cadenas entries. Original2D DXF acquired. |
| K3,K5 | Two separate PanasonicCP1a-12V/ACP331 | Exact manufacturer listing contains only2D; original2D DXF acquired. No five-leg or different relay variant substituted. |
| U9 | TITPS259480LYWPR/YWP0012A | Legacy TI CAD page reports no model for exact request; no public STEP established. Symbol/footprint adverts do not prove3D availability. |

Detailed evidence, source URLs, checks and acquired-file hashes:

- [Molex search](molex/SOURCE_MANIFEST.md)
- [Power-component search](power/SOURCE_MANIFEST.md)
- [Relay search and original drawings](relays/SOURCE_MANIFEST.md)
- [U9 search](efuse/SOURCE_MANIFEST.md)

## Exact J8/J10 manufacturer archive leads

Linked by the exact distributor pages; correct basenames have no leading zero.
The URLs are confirmed links, **not successful downloads** in this environment.

- [J8 manufacturer STEP archive](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/901/90130/901301120_stp.zip)
- [J10 manufacturer STEP archive](https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/901/90130/901301140_stp.zip)

Coverage included manufacturer download/catalog data, distributors, current
official KiCad model tree, public repository and alternate CAD-library leads.
This is a substantial bounded search, not proof that no model exists globally.
No login/registration, installer, model request, account/consent or challenge
bypass; no purchased parts, runtime, hardware or robot actions.

## Next practical step

Acquire exact files when supplier access works, or create explicitly labelled,
datasheet-dimensioned **provisional visualization/envelope models** with user
approval. The coordinator asked this optional choice during the search; no
answer had been received when this record was written. No generated envelope
has been built or associated. K1 body registration and every lead, height,
origin/orientation and clearance assumption must be resolved rather than guessed.
Do not rename the L500 STEP to the selected1L00 part or treat a physical drawing
as a redistribution license. New assets need native fit/persistence verification
on the isolated copy before promotion, with non-model preservation checks.

MOD1's existing visualization still represents two interface headers only,
not its external regulator assembly. F1's existing body is the PCB fuse-loop
header, not the external holder. Those external/mating/support envelopes are
separate from the ten currently missing PCB package bodies above.

## Current saved-design identity and validation boundary

Canonical PCB SHA256 remains
`B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
Project SHA256 remains
`175946CEE2766E70EF303F45D4C10BFAD01FA0AF601677E4288F455A4A4C70A1`.
Read-only audit confirms211footprints,182associations,181with available files,
1broken(J3),9unassociated packages and20intentionally bodyless test points.
Checks here are file hashes, source/model inventory and acquired-asset checks.
No ERC/DRC rerun, CAD fit, simulation or hardware check in this search-only pass.
The prior byte-identical board's624DRC findings are historical unchanged-source
evidence, not a fresh clean result. Context-memory validatorFAILs for stale
source snapshots; current task sources were inspected, no hashes rebased.
