# Molex exact-model search — 2026-10-20

Task mode: public asset sourcing only. Assigned write set: this folder. No KiCad,
CAD, UI, model association, shared document, configuration or hardware change.
No STEP/WRL/ZIP model was acquired; no substitute was selected.

## Exact targets and disposition

| Ref | Exact MPN / package identity | Result |
| --- | --- | --- |
| J3 | Molex 43650-0215 / 436500215; Micro-Fit 3.0 vertical, single row, two circuits, 3 mm pitch, polarizing peg | New proven manufacturer archive URL, transfer timeout. Existing third-party candidate remains under its recorded rights hold. |
| J8 | Molex 90130-1120 / 901301120; C-Grid III vertical shrouded 2x10, 2.54 mm pitch, no PCB locator | New proven manufacturer archive URL, transfer timeout. Missing model remains missing. |
| J10 | Molex 90130-1140 / 901301140; C-Grid III vertical shrouded 2x20, 2.54 mm pitch, no PCB locator | New proven manufacturer archive URL, transfer timeout. Missing model remains missing. |

Identity evidence: [Molex J3](https://www.molex.com/en-us/products/part-detail/436500215),
[Molex J8](https://www.molex.com/en-us/products/part-detail/901301120?display=pdf),
[Mouser exact J10](https://www.mouser.com/ProductDetail/Molex/90130-1140?qs=kEwmkoUtv7TlUNCg1ZfAdg%3D%3D).
This records nominal identity, not footprint fit or current-rating qualification.

## Distinct manufacturer route established in this pass

Earlier passes had guessed leading-zero filenames or inspected legacy URLs.
The distributor's explicit `STP File (Zip)` links now establish these exact modern
Molex endpoints, with **no leading zero** in the archive basename:

- J3: <https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/436/43650/436500215_stp.zip>
  linked from [Mouser J3](https://www.mouser.com/en/ProductDetail/Molex/43650-0215?qs=AplfTeSvkkDe0NAwMnlPNw%3D%3D).
- J8: <https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/901/90130/901301120_stp.zip>
  linked from [Mouser J8](https://www.mouser.com/en/ProductDetail/Molex/90130-1120?qs=cRUT3GdJqnymG45psxLmzA%3D%3D).
- J10: <https://www.molex.com/content/dam/molex/molex-dot-com/products/automated/en-us/3dcadmodels/901/90130/901301140_stp.zip>
  linked from the exact J10 page above.

Public web clicks returned cache-miss errors. A normal local J8 GET first failed
with the sandbox socket-permission error. Standard `require_escalated` public
download requests were then allowed by automatic approval review; they timed out
at 25 s for J8 and 20 s each for J3/J10. No local archive or partial model file
exists. These results show unsuccessful transfers in this environment, not global
unavailability or a rejected approval. No access-control workaround was used.

## Additional routes checked

- Current official KiCad **GitLab**, rather than the older GitHub directory view:
  [Connector_Molex tree API page 1](https://gitlab.com/api/v4/projects/kicad%2Flibraries%2Fkicad-packages3D/repository/tree?path=Connector_Molex.3dshapes&per_page=100&page=1)
  returned 90 entries; page 2 returned `[]`. No 90130, 43650 or Micro-Fit entry
  occurs in this complete directory response at retrieval. The JSON responses
  are retained. This is filename/tree evidence; it is not a claim that a model
  could never exist under a different library or unindexed repository.
- The locally installed KiCad 9.0 connector footprint directory has the exact J3
  footprint, but the inspected installed 3D model directory did not supply a
  matching model. No footprint source was changed.
- [Newark J8](https://www.newark.com/molex/90130-1120/connector-header-20pos-2row-2/dp/01AH1802)
  has an independent Farnell-hosted `CAD Multiple Formats EN` link. Web click
  returned an internal error; one ordinary local exact-product request returned
  the site's explicit HTTP403 security page. Stopped that route; no cookies,
  browser configuration or challenge handling was changed.
- [Ultra Librarian exact J3](https://app.ultralibrarian.com/details/e872652f-a2fd-11eb-9033-0a34d6323d74/Molex/436500215)
  advertises STEP/IGES/STL but explicitly says `Login to Download`. No login,
  registration, download action, API guessing or account change was attempted.
- [3D ContentCentral user-library listing](https://wwwcmnip.3dcontentcentral.com/parts/supplier/User-Library/19.aspx?page=314)
  indexes exact `MOLEX 43650-0215`, contributed by Andre L'Herault/Alero PCB,
  added 2015-02-02. Direct web access failed; no downloadable binary or
  applicable rights grant was established. This remains a lead, not an asset.
- [TraceParts exact J10](https://www.traceparts.com/en/product/rs-group-embase-pour-circuit-imprime-molex-cgrid-iii-40-poles-254mm-2-rangees-3a-droit?CatalogPath=TRACEPARTS%3ATP10016001005005&Product=10-05032010-135538)
  identifies 90130-1140 and lists STEP/VRML. It establishes another catalog
  advertisement only, not direct downloadable model bytes or reuse permission.
- Public GitHub commit searches for exact hyphenated MPNs returned zero J8/J10
  additions and only the two already-reviewed J3 repositories:
  `sebmalissard/kicad-my-libs` addition `d480a6cbbd5094470db64914466701b424af2c01`
  and `williamlin108/Klondike-Connect-4---2026` addition
  `c70cc6c77befdebacdc3061c05cff3526f86c6ff`. Neither resolves the prior rights
  hold; no duplicate binary was downloaded. Exact filename and targeted
  GitHub/GitLab/GrabCAD/3D ContentCentral searches yielded no additional usable
  licensed binary path. Search-engine non-results are not exhaustive absence.

Previously challenged Kynix/DigiKey and existing RS login routes were not
repeated. No installers, authentication, agreement changes or challenge bypasses.

## Retained evidence files

These files are responses, **not 3D models**. No model license is inferred from
their accessibility, and no open redistribution grant was established for a new
model. Do not associate the HTML response as a model or interpret it as product
data; it is an access-denied/captcha response retained for audit.

| Filename | Bytes | SHA256 |
| --- | ---: | --- |
| `kicad-official-page1.json` | 20889 | `17FF09D4F5A2872C6CC058BCF426A4A1A8C981405E96D8EF1AC147D78558FF17` |
| `kicad-official-page2.json` | 2 | `4F53CDA18C2BAA0C0354BB5F9A3ECBE5ED12AB4D8E11BA873C2F11161202B945` |
| `mouser-j10.html` | 13897 | `E21D30896F6B2977CDE15D1B9158687BDF2B840F13DEF72CF3E34CDBB7989595` |

## Checks and boundaries

- `git status --short --untracked-files=all`: initial refusal for SID ownership.
  Read-only `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all`
  succeeded. No global Git setting changed; existing changes preserved.
- `python agent_harness/software/validate_context_memory.py`: FAIL, listed
  sources stale. Current role/skill, common context/handoff, task manifests,
  current build-log checkpoint, control architecture and connector-plan evidence
  were inspected. No snapshot or context file was rewritten.
- `Invoke-WebRequest -UseBasicParsing -TimeoutSec 25` (J8), `-TimeoutSec 20`
  (J3/J10), with the exact archive URLs above and `-OutFile` inside this folder:
  all timed out after standard approved network escalation; no model acquired.
- Public GitHub API `search/commits?q=<exact MPN>&per_page=20`: read-only lookup;
  J3=2 existing additions, J8=0, J10=0.
- `Get-Content .../kicad-official-page1.json -Raw | ConvertFrom-Json` and name
  filtering: 90 entries, no target family; page 2 empty.
- `Get-ChildItem`/`Get-FileHash` verified retained file byte counts/hashes above
  and the absence of downloaded model files.
- Canonical board SHA256 at start and closeout remains
  `B9D4C84D7BCA9C82F317213B235C57A4AD275E7837DBA1B4BD76F509DD47ED56`.
  This worker performed no native-design writes.
- CAD import, visual body/pin/peg check, mounting-plane/origin check, saved model
  association, ERC/DRC, simulation and hardware checks: NOT RUN, outside this
  asset-only packet. Harness checks for contract changes were not needed.

## Next handoff

The coordinator retains J3's existing rights hold and J8/J10 missing status.
The concrete next source is the three newly proven modern manufacturer archive
URLs, accessible through a normal manufacturer download when service/network
access permits, or a human-supplied exact licensed model. Do not repeat failed
transfers without changed evidence. If acquired, retain archive notices/license,
hash original bytes, then qualify native fit on the isolated board copy: terminal
count/positions, key/pin1, J3 peg and retention variant, exact body envelope,
mounting plane and unit scale. Only the native design owner may associate and
promote after model-only preservation and reopen checks. No release or physical
qualification follows from this search.
