# Relay 3D acquisition — 2026-10-20

Scope: acquire public original assets for K1, K3 and K5 only. No KiCad, CAD,
UI, model association, native design or shared context changes. **No exact
STEP/IGES/WRL binary acquired.** Two original manufacturer CAD-listing JSON
responses are retained as negative availability evidence; they are not geometry.
The exact original manufacturer **2D DXF** drawings were also acquired for a
future explicitly approved dimensioned-envelope workflow; they are not 3D models.

## Exact target identity

| Reference | Current exact selection | Package evidence |
| --- | --- | --- |
| K1 | Panasonic **CB1a-T-P-12V / ACB36101** | High heat-resistant, sealed, PC board terminal, 1 Form A, four terminals 30/87/85/86. The plug-in CB1a-12V and bracket CB1a-M-12V are different selections. |
| K3 and K5 | Each a separate Panasonic **CP1a-12V / ACP331** | PC board terminal, 1 Form A, four terminals. Neither CP1 Form C, surface-mount CP1SA, nor five-leg CP1aH/ACPP341 applies. |

Current sources inspected: `PCB_A_KICAD_BUILD_LOG.md` (2026-10-20 checkpoint),
`PCB_A_INDIA_PARTS_SELECTION.md` lines72–75,95–98,113–133,
`PCB_A_PHYSICAL_PIN_MAPS.md` sections2–3, and component closure. Older
orientation/source snapshots are stale; current selection sources were checked
directly. Selection-source SHA256:

| Source under PCB/ | SHA256 |
| --- | --- |
| PCB_A_COMPONENT_CLOSURE.md | 84502764BD4BC05AF3E94F08E16FB821C7AD268B4DC03FF482B2CCCCA18ED911 |
| PCB_A_PHYSICAL_PIN_MAPS.md | 27C7C0251ED9F0EE7871373F972E90C5ED44D506FCBA628F0C2C57713DBE4188 |
| PCB_A_INDIA_PARTS_SELECTION.md | 8D4F3E93C42EA52C1AB3C78AAE7A833736BD1B4FC355E0796F88BBDCE5F68D47 |

## New public evidence and holds

1. **Manufacturer exact CAD listing queried successfully.** Panasonic's public
   [CAD page](https://industry.panasonic.com/global/en/downloads?part_no=ACP331&small_g_cd=117&tab=cad)
   is a dynamic shell. Its public
   [catalog script](https://jp.industry.panasonic.com/hubfs/pid-corp/app/js/main.js)
   defines the read-only GET endpoint `/ix/mechatronics/download/SearchCAD`.
   Normal GETs using the website's English parameters returned one exact
   listing for each target, with **`3d_links: []` and `cadenas_links: []`**.
   ACP331 lists only DXF3037121 (`acp331.dxf`); ACB36101 lists only
   DXF4178915 (`acb36101.dxf`, shared by sixteen explicitly listed CB variants).
   Thus the global filter's generic STEP/IGES options do not establish any 3D
   file for these relays. Raw response files below preserve the actual result.
   No download consent or authorization endpoint was invoked.
2. [Exact CP1a Europe page](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v)
   still offers 2D DXF and explicitly says a free SamacSys/SnapEDA registration
   is needed for the third-party CAD paths. Prior account-route hold retained.
   No login, account, request-to-create-model or installer action taken.
3. [DigiKey exact CP1A-12V model page](https://www.digikey.com/en/models/647156):
   normal direct GET returned a Cloudflare JavaScript/cookie challenge. Stopped;
   no challenge bypass, domain rotation or challenge-response file retained.
   Indexed guest-limit/download-failure templates do not prove an actual model.
4. [Public KiCad packages3D tree](https://api.github.com/repos/KiCad/kicad-packages3D/git/trees/master?recursive=1)
   returned successfully. Panasonic relay paths were JW1/JW2 only; no CP1/CB1
   entry. This checks that repository tree, not every licensed repository.
5. New publicly linked STEP leads at MRS were excluded by exact suffix:
   [12V standard relay](https://www.mrs-electronic.com/produkte/detail/standardrelais-12v)
   model1.015.107.00 is **CB1A-M-12V**, bracket type; the
   [24V page](https://www.mrs-electronic.com/produkte/detail/standardrelais-24v)
   model1.015.203.00 is **CB1A-R-24V**, resistor/plug-in type. Neither is
   ACB36101. No substitute file acquired or altered.
6. [STLabs PDM project](https://stlabs.is/project5) names CP1A-12V in a real
   board/BOM, but provides images/datasheet references rather than downloadable
   source/model files. No model or redistribution license established.
7. Exact-part STEP/STP/IGES/WRL and public GitHub/web searches did not establish
   another exact downloadable geometry file. Prior SnapMagic CB1A-T-P-12V page
   has no proven preview and mixes MAT/Panasonic presentation; prior hold kept.

Prior attempts read before work:
`PCB/_3d_completion_20261020/sourced-assets/SOURCE_MANIFEST.md` and
`remaining-components/SOURCE_MANIFEST.md`. Their blocked account routes were
not retried; new work resolved the previously opaque manufacturer CAD metadata.

## Retained source responses

- `Panasonic_ACP331_CAD_listing.json`: original response from
  <https://hubspot-gateway.industry.panasonic.com/ix/mechatronics/download/SearchCAD?part_no=ACP331&small_g_cd=117&disp_lang_cd=2&file_lang_cd=2&offset=0&per_page=10>
- `Panasonic_ACB36101_CAD_listing.json`: original response from
  <https://hubspot-gateway.industry.panasonic.com/ix/mechatronics/download/SearchCAD?part_no=ACB36101&small_g_cd=117&disp_lang_cd=2&file_lang_cd=2&offset=0&per_page=10>

Manufacturer data, not an open-source licensed model. Panasonic's page footer
states copyright Panasonic Industry Co., Ltd.; no open redistribution license
for geometry established. No model license/notices can be claimed because no
3D model was acquired. The ACP331 DXF embeds **All Rights Reserved Copyright,
(C) Panasonic Industrial Devices Obihiro Co., Ltd.** and title
`ACP331 / CP1a-12V`, date2012-07-02, scale1:1, mm. ACB36101 DXF embeds title
CB RELAY/DIMENSIONS, date2004-12-08, scale1:1, mm; Japanese title characters
need the original DXF code-page interpretation rather than default UTF-8.

| Retained original file | Bytes | SHA256 |
| --- | ---: | --- |
| Panasonic_ACB36101_CAD_listing.json | 866 | 06E29685B2C19586DFE8D8D667BE15E4045462478F6F29ED2BF8CD9859F1BFE1 |
| Panasonic_ACP331_CAD_listing.json | 696 | 05EA7197B1B014CDA7B569ED7B5C4BC8CE8601A5C18176D7055D88BBC81A5812 |
| Panasonic_ACB36101_original.dxf | 34988 | 03EC6119533A36FECD6F3D423B933551218800ED80A4BB3A8AECA8B27362FB1F |
| Panasonic_ACP331_original.dxf | 24622 | 3948BE1AF6AA80AC69F30FDE929454786552E76A31F36CBA7653102F2ADE1093 |

Original drawing URLs:

- <https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acb36101.dxf>
- <https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acp331.dxf>

Best mechanical handoff: `PCB_A_PHYSICAL_PIN_MAPS.md` lines81–127 gives K1's
26x22x25mm body and all four nominal terminal centres, plus the exact ACP331
14x13mm body registration and four centres. K1 exact Y body registration is
explicitly unresolved there; do not invent a centred envelope. The ACP331
top-view nominal body bounds relative COM are X[-12.4,1.6], Y[-7,6]mm.
Its four top centres are project1(-2.7,4.5),2(-8.7,4.5),3(0,0),4(-10.7,0)mm.
K1 top centres are30(0,0),87(-17.9,0),86(-9.5,-8.4),85(-9.5,8.4)mm.
Do not infer heights, lead protrusion, standoffs or rounded-case detail from
these footprint/body pointers. Inspect the acquired original DXF and current
[CB catalog](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cb.pdf)
and [CP catalog](https://industry.panasonic.com/ac/cdn/e/control/relay/vehicle/catalog/mech_eng_cp.pdf)
before creating a labelled provisional visualization. No envelope was generated.

## Checks and next handoff

- `git status --short --untracked-files=all` initially failed ownership check;
  command-local `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all -- PCB/_3d_search_20261020/relays` worked. No global Git change.
- `python agent_harness/software/validate_context_memory.py`: exit1, stale
  source snapshots. No snapshot/handoff rewrites. Electrical role/skill and
  current sources read directly.
- Normal network read first hit sandbox socket restriction. Normal
  `require_escalated` public read approved and succeeded; no access expansion,
  installation, credentials or project upload.
- Original JSON and DXF acquired with `curl.exe --fail -L --max-time 25 URL -o
  assigned-path`; four HTTP-success downloads. JSON parsed with
  `Get-Content -Raw | ConvertFrom-Json`: each total1, zero3D/CADENAS entries.
  Both DXFs begin `SECTION / HEADER / $ACADVER / AC1003`; ASCII entity-group
  inspection confirmed titles/date/mm and retained embedded notice. No CAD
  conversion/render or mechanical dimension reconstruction performed.
- `Get-FileHash -Algorithm SHA256` and `Get-Item` checked every acquired file;
  exact byte counts/hashes are above. Final scoped Git status lists these four
  new evidence assets plus this manifest, and no existing file changes here.
- No electrical/source edits requiring ERC/DRC, no simulation or hardware
  operation. Fit/origin/orientation/height/pin qualification remains with the
  coordinator and is **unverified**.

Next useful handoff: obtain exact supplier/manufacturer STEP through its normal
authorized account workflow or from Kartik. The manufacturer public listing
currently exposes only 2D for both targets; another identical catalog-shell
search will not close that gap. Even an acquired file must be checked against
the selected four-terminal body/lead drawing before native association.
