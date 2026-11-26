# Missing-model asset handoff — 2 November 2026

These are **original, simplified drawing-derived provisional visualization
assets**, not downloaded supplier CAD. The user previously authorized this
fallback when exact public supplier files cannot be obtained. All nine assets
are clearly named `PROVISIONAL`; they cover the 18 populated footprint references
that had no model in the saved baseline. TP1–TP20 and H1–H4 remain intentionally
bodyless. Existing models were not changed by this asset task.

## Attachment mapping

`model-mapping.json` is authoritative for assets, references, dimensions,
provenance, omissions, units, hashes and transforms. Every WRL is a flat mesh
with vertices in **mm divided by 2.54**. KiCad attachment: scale **1,1,1**,
rotation **0,0,0**, offset **0,0,0 mm**. Model X is footprint X; model Y is
negative footprint Y; model Z is upward from the board. MOD1 needs two instances
of `Wurth_691137710002_PROVISIONAL.wrl`: offset `(0,0,0)` and `(20,0,0)` mm.
Native placement angles are applied by KiCad automatically, not baked in here.

For F2–F9 also append `Littelfuse_0287_ATOF_INSERTED_ASSUMED_PROVISIONAL.wrl`
as a **second** model at the same zero offset/rotation, scale1. Keep the holder.
This makes the inserted fuse visible. The fuse lower plastic face is **ASSUMED**
at holder nominal top Z=7.37 mm; assumed plastic top is19.67 mm. Neither maker
drawing establishes assembled seating. This is not packaging/clearance proof.
Neutral gray does not represent a current rating, health or operating state.
Fuse source: [Littelfuse0287 datasheet, page2, revised02/04/2025](https://www.littelfuse.com/assetdocs/littelfuse-datasheet-287-atof?assetguid=43dcdce8-8ca2-426f-8998-7e566f048d40).
Nominal overall19.1×5.1×18.8 mm, bladeextension6.5, blade width5.2, outerblade
extent14.5, blade thickness0.7 mm. Body shoulders/moulding/link are simplified.

| Asset | References | Basis and important limits |
|---|---|---|
| Wurth_691137710002_PROVISIONAL | J3/J4/J6, MOD1 twice | Maker nominal 10×7.5×11.5 mm; 5 mm terminal pitch; wire entry +footprint Y. Apertures, screws, pins and internal clamp simplified. |
| Wurth_691218410002_PROVISIONAL | J2 | Maker nominal 15.24×12.5×21.5 mm plus 0.6 mm interlock; 7.62 mm pitch; wire entry +footprint Y. Internal clamp omitted. |
| Wurth_744325330_WE_HCI1050_PROVISIONAL | L5 | Maker Rev3.5, 16 Sep 2014; 10.2 mm nominal square body, 10.5 mm terminal extent, 4.7 mm height. Nominal visualization, not maximum tolerance envelope. |
| Keystone_3557_2_HOLDER_ONLY_PROVISIONAL | F2–F9 | Maker RevC, 24 Feb 2015; 19.81×6.73×7.37 mm body; leg grid 13.47×3.40 mm. **Holder only; ATO fuse element and installed height are not represented.** |
| Connfly_DS1013_20_ProjectGrid_PROVISIONAL | J8 | Maker RevG2018: shell 33×9.1×8.8 mm, 20 contacts, 2.54 mm pitch, 0.64 mm square pins. Internal wall/key detail approximate. |
| Connfly_DS1013_40_ProjectGrid_PROVISIONAL | J10 | Same family, 58.4×9.1×8.8 mm, 40 contacts. Project key +footprint Y; this does not qualify factory numbering or cable mating. |
| TI_RPA0010A_3x3_BODY_ONLY_PROVISIONAL | MOD3 | TI package 4224047/A, Jan2018: nominal 3×3 mm body, maximum 1 mm height. **Body only; complex HotRod terminal geometry intentionally omitted.** |
| TI_RGE0024M_4x4_2EP_PROVISIONAL | U14 | TI package 4223975/B, Mar2018: nominal 4×4 mm body, maximum 1 mm height; 24 perimeter terminals and separate 2.7×1.45 / 2.7×0.85 mm exposed pads. Simplified rectangular faces. |

Cosmetic face patches/index dots extend 0.01–0.04 mm above the package body and
are explicitly visual aids. Terminal screw/entry shape, IDC inner wall/key gap,
and fuse-holder internal contact geometry are approximate. No cable, wire bend,
screwdriver, inserted seating, service, thermal or tolerance-envelope qualification
is implied. The model is not a basis for manufacturing the component.

## Sources and bounded search result

Exact official Würth public STEP links were located:

- [691137710002 STEP](https://www.we-online.com/components/products/download/691137710002%20%28rev1%29.stp), maker page lists 603.9 kB.
- [691218410002 STEP](https://www.we-online.com/components/products/download/Download_STP_691218410002%20%28rev1%29.stp), maker page lists 540.7 kB.
- [WE-HCI1050 STEP](https://www.we-online.com/components/products/download/WE-HCI_1050_744325%20%28rev1%29.stp), maker page lists 602.1 kB.

Web binary retrieval was unsupported/timed out; authorized public HTTP shell
download attempts returned HTTP403 or an HTML page, rather than STEP. The HTML
responses were rejected and not attached. URLs are preserved in
`download_urls.json` for a future ordinary supplier download.

Follow-up used an approved narrow public download outside the restricted network
sandbox. All3 Würth links still returned HTTP200 `text/html`,1916bytes, headed
**Challenge Validation**. The cause is the manufacturer web challenge, not just
the sandbox. No challenge bypass was attempted. `public-download-retry.json`
records response types and short prefixes. No STEP was accepted. Littelfuse's
shell download returned403, but the primary PDF was readable using web PDF
extraction; page2 dimensions were inspected for the provisional fuse model.

Keystone's [3557-2 product page](https://www.keyelco.com/product.cfm/product_id/296)
offers the STEP file after entering an email address. No address was submitted.
Distributor CAD options required login or did not expose a working public file.
TI's RPA/RGE package CAD is served through external CAD workflows; public EVM
pages exposed user guides but no direct useful model archive. No authenticated
CAD service was used. Installed stock KiCad QFN24 models were rejected for U14
because they have one exposed pad, unlike exact RGE0024M. Stock IDC models were
not passed off as exact Connfly geometry. Obsolete project Molex, TDK and old
USB-module models were not reused.

Dimensional evidence already in this project, read without modification:

- `PCB/_cost_migration_20261030/evidence/keystone-3557-2-revC.pdf`
- `PCB/_cost_migration_20261030/evidence/connfly-ds1013.pdf`,
  [manufacturer drawing](https://en.connfly.com/static/upload/file/pdf/DS1013.pdf)
- `PCB/_cost_migration_20261030/evidence/we-744325330-maker-mirror.pdf`,
  [maker drawing](https://www.we-online.com/components/products/datasheet/744325330.pdf)
- `PCB/_cost_migration_20261030/evidence/tps56837.pdf`,
  [TI TPS56837 datasheet](https://www.ti.com/lit/ds/symlink/tps56837.pdf)
- `PCB/_cost_migration_20261030/tps25982-current.pdf`,
  [TI TPS25982 datasheet](https://www.ti.com/lit/ds/symlink/tps25982.pdf)
- Current `AMR_Terminals`, `AMR_CostMigration` and `AMR_Orin_Input` footprints,
  with exact current pad origins and body datum descriptions.

These files are original generated geometric representations. Manufacturer
drawings and downloaded CAD, when obtained later, retain their owners' rights;
no supplier CAD redistribution license is asserted here. No manufacturer image,
trademark artwork or source CAD was copied into the generated meshes.

## Validation and next handoff

`verify_models.py` reads back the actual WRL files, converts their vertices to
mm independently, verifies declared bounds, finite/index-valid meshes and file
hashes, and emits `geometry-checks.json` and `provisional-models-preview.png`.
The preview is a source-asset view, not evidence of correct native board
attachment. The parent must attach via Konnect, then verify KiCad rendering,
origin, orientation and scale on the current saved board. No native files,
footprint assignments, net connectivity or user component placements were
modified by this child asset-sourcing task.
