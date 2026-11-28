# Current AMR PCB projects

Open the corresponding KiCad project:

- `AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro`: current main power/safety board.
- `AMR_USB_Converter/USB_5V_Daughtercard_DRAFT.kicad_pro`: current USB daughtercard draft.
- `AMR_Orin_Converter/Orin_12V_Daughtercard_DRAFT.kicad_pro`: current Orin daughtercard draft.

Current project schematics, board layouts, rules, local symbols, footprints and 3D models are retained byte-for-byte. Top-level engineering notes retain requirements, design decisions and outstanding holds. Historical source snapshots, backups, personal settings, caches, build tools and generated review artifacts are excluded. The legacy `AMR_pcb` project and distinct legacy Drive settings are intentionally omitted.

Some engineering notes reference historical evidence omitted from this working tree. Previously tracked evidence remains at commit 7299c76f633c3a4585887e20a6eff3e21c9a2408 on branch codex/laptop-handoff-20261126. This migration does not rewrite existing Git history.

The current main project has existing KiCad 9 absolute standard-library paths and both KiCad 9 and 10 standard model variables. Install matching standard libraries or remap those paths in KiCad. All referenced local project libraries and models are retained.

See `migration-2026-11-28/manifest.json` for source identities. Clone this repository outside Google Drive to resume PCB work. This is a storage migration, not an electrical or fabrication approval; current routing and hardware qualification holds remain.
