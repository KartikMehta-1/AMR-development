# PCB-A power 3D asset search — 2026-10-20

Asset acquisition only for MOD2, RSH1 and L4. No CAD/UI/design mutation.
Only this new folder was written. Existing user and other-agent work preserved.
U9 was reassigned to the primary coordinator; no duplicate search performed.

## Result and identity

**No exact accepted model for MOD2, RSH1 or L4 acquired.** One real CSS4J
**L500F** model recovered as a restricted reference candidate. It is not the
selected RSH1 **1L00F**, has a documented package-height difference, and must
remain unassociated. No CAD opening, footprint association, geometry edit,
rotation, origin adjustment, layout or UI action was performed.

Current local selection sources inspected:

| Source | Evidence | SHA256 |
| --- | --- | --- |
| `PCB/PCB_A_COMPONENT_CLOSURE.md` | line60 RSH1 CSS4J-4026R-1L00F,1mohm; line64 L4 SRP1265A-330M,33uH | `84502764BD4BC05AF3E94F08E16FB821C7AD268B4DC03FF482B2CCCCA18ED911` |
| `PCB/PCB_A_INDIA_PARTS_SELECTION.md` | line223 MOD2 I1C2W010A120V-001-R | `8D4F3E93C42EA52C1AB3C78AAE7A833736BD1B4FC355E0796F88BBDCE5F68D47` |

The current build-log identity references agree. Prior manifests under
`PCB/_3d_completion_20261020/{sourced-assets,remaining-components,remaining-converters}`
were read first to avoid repeated known-denied downloads.

## Acquired restricted reference candidate

Official [TI TIDM-02009 page](https://www.ti.com/tool/TIDM-02009) links the public
[TIDM821.ZIP CAD archive](https://www.ti.com/lit/zip/TIDM821).
Its [BOM](https://www.ti.com/lit/pdf/tidm818) lists CSS4J-4026R-L500F in the
inverter assembly. Normal HTTP byte-range GETs acquired only the relevant
directory and compressed member, not the whole approximately93MB archive.
No authentication, installation, portal consent or challenge bypass was used.

Retained source chain:

1. Archive tail: HTTP Range `-65536`, retained `TIDM821_directory_tail.bin`.
2. Outer central directory identifies stored nested ZIP
   `EVT_010 Inverter_R2.zip`, local-header offset52097069,23-byte name,
   nested-data start52097122,9546383bytes.
3. Range `61578000-61643504` retains its directory tail in
   `EVT010_directory_tail.bin`.
4. Inner central directory identifies
   `EVT_010 Inverter_R2/inverter_r7.PcbDoc`, inner local-header offset1598280,
   compressed954398bytes, uncompressed2911232bytes.
5. Range `53695401-54650311` retains its local header, compressed member and
   limited following bytes in `EVT010_board_zip_member.bin`. Header begins
   at index1. Standard ZIP raw-DEFLATE gives2911232bytes and CRC32`3234651B`,
   equal to its original ZIP header. PcbDoc SHA256
   `63418FF5BFEB442CF72F323CBC97B0516141CC676DDC5BA658256912705BE7DF`.
6. OLE `Models/Data` explicitly names
   `Res_CSS4J-4026R-L500F_4026.STEP`; model ID
   `{733FB295-4AC7-4A54-AC56-9A0F84417CAD}`, checksum`-648689542`.
   OLE `Models/5` is118591 zlib-compressed bytes, SHA256
   `03DF2EDC2006E2E098AAB37687709691BCD0A48CB07DC2C5063F255F670D4507`.
   Standard zlib decompression gives the retained STEP exactly.
7. Range `95547454-95623605` retains the archive's original notice ZIP member.
   DEFLATE length/CRC checks pass; extracted original PDF retained below.

| Retained file | Bytes | SHA256 |
| --- | ---: | --- |
| `Res_CSS4J-4026R-L500F_4026.STEP` | 759395 | `96EE875A0161A5E7632B4200AD84EFF59523C60D706BFF34D683A925F90ED144` |
| `TIDM821_Important_Notice_and_Disclaimer.pdf` | 80319 | `DEAF93A01E047B57E348EC1F82A2DF80B0FA2133F1F78DCF53F454971241EC0A` |
| `TIDM821_directory_tail.bin` | 65536 | `60427391313114F166C5424956932D8E462A11E12167F6C7BA36BCD565B1ED77` |
| `EVT010_directory_tail.bin` | 65505 | `0C607EC2C970FB52A57E4B04E8298889E0CF59AA0B103E52BA15EB7041D3EB81` |
| `EVT010_board_zip_member.bin` | 954911 | `DB59F5257784E0AE32BDAC25FBBB65BBDB7662AD77020EE5558A6CEEFD153C41` |

STEP header: original path names `Bourns CSS4J-4026R-L500F/1.stp`, author
`Karem`,2019-11-06T11:36:09+02:00, Autodesk Inventor2015, ST-DEVELOPERv15.6.
AP214 `AUTOMOTIVE_DESIGN`; millimetre SI units present. Header/trailer pass,
13837 entity definitions/13837 unique IDs, zero unresolved entity references,
9 `MANIFOLD_SOLID_BREP` entities. These are file-structure checks, not a kernel
solid-validity or geometry/dimension check. Original geometry authorship is
not independently established by its distribution in a TI archive.

Source Altium transform ROTX/ROTY=0,ROTZ=270,DZ=0 is retained as provenance
only; it is not an approved KiCad transform.

### Exact mismatch and rights hold

The current [Bourns CSS4J-4026 datasheet](https://www.bourns.com/docs/product-datasheets/css4j-4026.pdf),
Rev01/26, printed page2, gives Hmax3.04mm for L500x versus2.70mm for selected
1L00x. Their common family name does not establish identical 3D geometry.
A larger conservative visualization envelope could be proposed only after
checking the acquired geometry and permitted use; it is not an exact replacement.
Terminal geometry, body dimensions, seating height, origin, visual fit and
clearance were not checked natively and remain HOLD.

`pdftotext TIDM821_Important_Notice_and_Disclaimer.pdf -` was read. Its notice
limits resource use to application development with the TI products described
in the resource, prohibits other reproduction/display, and grants no third-party
IP license. **No general reuse or redistribution license has been established.**
Retain notice and original source evidence; do not publish or promote this file
as a rights-qualified replacement model. The electrical BOM remains1L00F.

## Other practical search outcomes

| Target / route | Evidence and disposition |
| --- | --- |
| MOD2 TDK standard-pin -001-R | [EMEA manufacturer page](https://www.emea.lambda.tdk.com/uk/products/i1c) links3D back to the existing TDK product-center source; not an independent alternate binary. [Exact Mouser page](https://www.mouser.com/en/ProductDetail/TDK-Lambda/i1C2W010A120V-001-R?qs=iLKYxzqNS74jbHgDc5Ip9g%3D%3D) offers external library-loader/SnapMagic workflow, no direct model established. Existing AccessDenied endpoint not retried. No -004/-005 long-pin substitute used. |
| RSH1 maker family | [Bourns family listing](https://www.bourns.com/resources/design-tools/engineering-files-list?Folder=css4j-4026) still points to previously-denied maker STEP. No repeated binary request. Exact DigiKey/SnapMagic/UltraLibrarian routes remain unproven/account-gated as prior evidence records. |
| L4 new maker URL resolved | [AEC-Q200 index](https://www.bourns.com/resources/design-tools/design-files?product=magnetic_products_power_inductors_aecq200_compliant) -> [SRP1265A listing](https://www.bourns.com/resources/design-tools/engineering-files-list?Folder=SRP1265A) -> [SRP1265A series.stp](https://www.bourns.com/engineering/SRP1265A/SRP1265A%20series.stp). Public web fetch recognized STEP content type; actual local normal GET after socket approval returnedHTTP403. Stopped; no geometry retained. |
| L4 distributor documents | [Exact Newark page](https://canada.newark.com/bourns/srp1265a-330m/surface-mount-power-inductor-aec/dp/78X5422) indexes a3D Product Image. Normal read hit securityHTTP403 after socket approval; stopped. No cookie clearing, regional retry or bypass. |
| L4 TI embedded-model lead | [TIDA-01389 official page](https://www.ti.com/tool/TIDA-01389) links [TIDRQE8.ZIP](https://www.ti.com/lit/zip/TIDRQE8). Archive acquired intact; all8 embedded model records inspected. Although its BOM uses SRP1265A-100M, no inductor STEP exists among those records. No unrelated model extracted. |
| Other public repository leads | Searches for exact/family STEP/STP names did not find a proven exact model with suitable rights. Flux showed different-value family assets/account route; not acquired. HardLabs indexed `dpeckham/eswitch` and `iamdarshg/drone-arm` with CSS4J-L500F but explicitly reported no repository license; no model copied. Search absence is not proof no model exists. |

The retained negative-evidence TI archive is `TIDA01389_TIDRQE8.zip`,507047bytes,
SHA256`4EF6594DD3CAE5C03A22F358C82EA6B516E4435BFB44D2040753D1EFDA8EC94A`.
Its original important notice remains inside the archive. No model author or
redistribution permission is inferred from that archive.

## Exact checks and limits

- `git status --short --untracked-files=all`: ownership-mismatch failure.
  Command-local `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all`
  succeeded; substantial existing changes seen. No global configuration change.
- `python agent_harness/software/validate_context_memory.py`: FAIL/exit1,
  stale listed electrical/PCB/context sources. Relevant current role, skill,
  architecture, connector, selection/build-log sources inspected. No snapshot,
  role, skill, permission or context rewrite.
- `curl.exe --fail --location --max-time 30 'https://www.bourns.com/engineering/SRP1265A/SRP1265A%20series.stp' --output 'PCB/_3d_search_20261020/power/SRP1265A_series.stp'`:
  first socket-denied; normal approved retryHTTP403; no output asset.
- `curl.exe --fail --location --max-time 30 https://www.ti.com/lit/zip/TIDRQE8 --output PCB/_3d_search_20261020/power/TIDA01389_TIDRQE8.zip`: PASS.
- TI range acquisitions used `curl.exe --fail --location --range <range> --max-filesize <100000-or-1100000> --max-time <25-to-60> https://www.ti.com/lit/zip/TIDM821 --output <retained-file>`:
  all four ranges above PASS. These were public source GETs after normal socket
  escalation, not an access-control bypass.
- `python PCB/_3d_search_20261020/power/inspect_assets.py`: PASS. Uses already
  installed `olefile`, standard ZIP/DEFLATE/zlib and hash checks; recreates only
  exact model/notice bytes in this assigned folder. No downloaded code executed.
- `pdftotext PCB/_3d_search_20261020/power/TIDM821_Important_Notice_and_Disclaimer.pdf -`: PASS; restrictive notice read.
- No simulation, native solid opening, visual-fit, PCB electrical checks or
  hardware checks. Asset-only changes do not establish design readiness.

Next handoff: primary coordinator retains MOD2/L4 exact-model holds and RSH1
exact-geometry/rights holds. Any dimensional provisional model needs its own
authorized generation/acceptance step; this search has not created one.
