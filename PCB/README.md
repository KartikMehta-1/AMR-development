# Current AMR PCB source

The latest saved routed main board is `PCB/_cost_implementation_20261104/working/AMR_Power_Safety_A.kicad_pro`. The dated parent directory is a current working project, not an obsolete backup. Its native board SHA-256 is `16c8762f832202b746ecf5ccd4e2363bc0c849039a039d4099624c0fdae56dbf`. Open this project in KiCad 10.

`AMR_USB_Converter` and `AMR_Orin_Converter` contain the related current daughtercard drafts and referenced libraries. Retain this relative directory structure. All 97 native files in `docs/project/pcb_a_transfer_manifest_20261126.json` are verified against the original saved handoff blobs. Local symbols, footprints, schematic sheets, rules, model assets and their licenses are included.

Older `AMR_Power_Safety_A/AMR_Power_Safety_A` and legacy `AMR_pcb` source copies, historical review dumps, backups, caches and development tools are excluded. Existing historical commits remain available without rewriting history. Top-level engineering notes may contain historical links; recover omitted evidence from source handoff commit 7299c76f633c3a4585887e20a6eff3e21c9a2408.

Native editing uses the [project-specific Konnect MCP](../tools/konnect/README.md). Its source archive, manifest, build instructions and registration example are under `tools/konnect/`. The original workstation handoff is available with `git show 7299c76:LAPTOP_HANDOFF.md`.

Two stock-library entries still use KiCad 9 Windows installation paths, and models reference both KICAD9_3DMODEL_DIR and KICAD10_3DMODEL_DIR. Install/remap the corresponding standard libraries in KiCad. Native files were not edited during migration. This is not an electrical, routing or manufacturing readiness approval. Clone outside Google Drive to resume work.
