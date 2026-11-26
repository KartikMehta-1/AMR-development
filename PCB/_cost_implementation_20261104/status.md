# PCB-A cost changes completed — 4 November 2026

The verified design is saved in the **main PCB-A project**, not only in the working copy:
[`AMR_Power_Safety_A.kicad_pro`](../AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro).
This closes the requested component migration through schematic, local libraries and PCB. Placement/routing and physical qualification remain open.

## Implemented selections

|References|Saved selection|Design change|
|---|---|---|
|F1|Littelfuse `0299030.TXN` plus Keystone `3555-2`|Onboard MAXI 30 A, 32 V fuse and PCB holder; separate purchased items. Replaces the external main-fuse connector arrangement.|
|K1|Hongfa `HFV16-P/12-HST`|Manufacturer-drawing symbol/pin map and eight-lead PCB footprint.|
|K3, K5|Hongfa `HFKW/012-1ZW`|Five-lead SPDT footprints. NO output changes from old pin 4 to actual pin 5; NC pin 4 explicitly unused.|
|L5|Bourns `SRP1265A-3R3M`|3.3 uH USB inductor, matching maker-based land pattern and shared package model. L4 remains 33 uH.|
|MOD3|TI `TPS56836RPAR`|Same package/pinout and existing passives; Out-of-Audio light-load mode.|
|R43|Yageo `RT0805BRD0727K4L`|27.4 kΩ, 0.1%, 25 ppm/K.|
|R44, R46|Yageo `RT0805BRD0710KL`|10 kΩ, 0.1%, 25 ppm/K.|
|R45|Yageo `RT0805BRD0733K2L`|33.2 kΩ, 0.1%, 25 ppm/K.|
|R47, R49|Vishay `CRCW08051K00FKEA`|1 kΩ, 1%.|
|R48|Vishay `CRCW0805100KFKEA`|100 kΩ, 1%.|
|U14|**Retained** TI `TPS259824LNRGER`|The cheaper 8 A candidate sacrifices current/thermal headroom. A 90 W reserve at 11 V already exceeds 8 A before losses.|

MPN/manufacturer fields, footprint assignments, relevant sheet notes and PCB fields are synchronized. Resistors retain their existing 0805 footprints. New relay/fuse envelope models are explicitly **provisional**, derived from drawings for visualization rather than exact fit qualification.

The indicative fitted-component budget is approximately **₹8,300–8,500 before GST**, retaining U14 and including both F1 items. This is about ₹2,000 below the reconciled comparison basis; it is not a checkout quote. Fabrication, assembly, freight, harnesses and spare inventory are additional. The earlier connector-only F1 line omitted its external fuse assembly, so replacing F1 is not credited as an automatic saving. [Selection, source and pin-map evidence](selection-and-pinmaps.md); [separate F1 assembly items](F1-assembly-items.csv); [exported BOM](final-bom.csv).

## Preservation and verification

- A dependency-complete 81-file backup was hash-verified before editing. All canonical preimages still matched immediately before promotion.
- Main PCB saved using native KiCad **Save a Copy** after the independent working-copy review. All 13 promoted schematic/library/model assets match their reviewed hashes.
- Saved main PCB SHA256: `c9702349341d475799caa207212b854ab4ea2c2e419ab731540603cb8366445b`, byte-identical to the reviewed working board.
- Project settings remain unchanged at SHA256 `ba4367ea0f32b4cb433aa9d2a2a5eaf0c74b2a16696a00ab132422c6f0352c2d`. Board setup, outline, groups, zone definitions and unrelated native footprint content are preserved; fill caches were refreshed.
- All 221 footprint identities, positions, orientations, layers and symbol paths retained. TP1–TP20 remain excluded from position files, with their other assembly attributes preserved.
- 417 original track segments and all 14 original vias retained exactly. Eight obsolete relay-coil stub segments replaced with 11 short 0.5 mm segments and two 0.60/0.30 mm vias. Four power extensions (two 6 mm drive, two 5 mm arm) connect existing output tails to the new NO pin 5. Final inventory: 432 segments, 16 vias.
- `verify_migration.py --native`: **PASS**. Exported netlist equality passes after the intended K3/K5 NO-pin renumbering and explicit unused NC pins.
- Root ERC: **0 errors, 0 warnings**, rerun against the canonical schematic after promotion.
- Saved/refilled DRC: **0 non-connectivity errors**, **289 missing connections**, **151 design warnings**, plus four existing optional schematic-parity placeholders. No new warning records versus the baseline. This is not a clean DRC or fabrication release.
- Independent focused review accepted promotion to the placement/routing stage. Changed Pack Entry, drive, arm, logic and USB pages were visually reviewed.

Evidence: [preservation](final-native-preservation.json), [connectivity](schematic-connectivity.json), [canonical ERC](canonical-erc.json), [saved DRC](final-drc.json), [promotion manifest](promoted-assets.csv). Read-only preservation check used:

```powershell
& 'C:/Users/Kartik/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe' -B PCB/_cost_implementation_20261104/verify_migration.py --native
```

## Resume here

Open the main project above and continue placement/routing. The replacement parts retain their anchors, but changed physical bodies/pad positions need placement attention. In particular, connect all parallel K1 and F1 power leads with suitable copper, retain fuse access and check relay/connector body clearance. Continue the manually routed circuits and power paths, then clear outstanding DRC findings before manufacturing outputs.

Prototype checks still include coil heating and release/suppression behavior, relay switching duty, MAXI fuse inrush/fault/selectivity and source-lead protection, USB voltage-limit tolerance, converter thermal behavior and real part fit. HFKW full-pack continuous-coil screening is limited to local air ≤60 °C. No physical validation, procurement, energizing or fabrication approval was performed.
