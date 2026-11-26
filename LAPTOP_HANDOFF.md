# AMR laptop handoff

Checkpoint prepared on 2026-11-26 from Kartik's development workstation.
This preserves ongoing development; it is not a manufacturing release or
robot hardware-acceptance result.

## Get this checkpoint

Install Git and Git LFS, authenticate to the existing GitHub repository, then run:

```powershell
git lfs install
git -c core.longpaths=true clone --branch codex/laptop-handoff-20261126 https://github.com/KartikMehta-1/AMR-development.git
cd AMR-development
git config core.longpaths true
git lfs pull
git submodule update --init --recursive
```

SSH is an alternative if the laptop's SSH key is registered with GitHub:

```powershell
git -c core.longpaths=true clone --branch codex/laptop-handoff-20261126 git@github.com:KartikMehta-1/AMR-development.git
```

Clone the repository rather than downloading individual files. Keep its directory
structure: the custom converter libraries have relative references between folders.
The handoff checkpoint includes the current files and the content of three local
commits that were ahead of origin/main. Those unpublished commits contain oversized
raw CAD blobs, so the new checkpoint is based directly on origin/main and uses LFS
for the three oversized assets. The workstation's original local main/history is
retained; the handoff does not replace origin/main or rewrite published history.
No LFS history migration was performed. Run `git lfs ls-files` to check the three
assets; `git lfs pull` downloads their actual contents if a clone only has pointers.

## Open the current PCB-A project

Install KiCad 10 with its standard symbol, footprint and 3D-model libraries. The
workstation used KiCad 10.0.6. The latest saved manual placement/routing work is in:

```text
PCB/_cost_implementation_20261104/working/AMR_Power_Safety_A.kicad_pro
```

Open that project and its schematic/PCB from the KiCad project manager. Despite
its dated folder name, this is the current routed working project at the checkpoint.
Its saved board SHA256 is:

```text
16c8762f832202b746ecf5ccd4e2363bc0c849039a039d4099624c0fdae56dbf
```

The older project below is retained for history and comparison. Do not overwrite
the newer working project with it:

```text
PCB/AMR_Power_Safety_A/AMR_Power_Safety_A/AMR_Power_Safety_A.kicad_pro
```

Custom symbols, footprints, local 3D models, converter libraries, BOM CSVs, component
selection evidence, migration records and design plans are included in the repository.
`docs/project/pcb_a_transfer_manifest_20261126.json` records exact saved-byte hashes
for 97 native project/library/model files and their staged Git object identities.
See `docs/project/AMR_project.md`, `PCB/PCB_A_KICAD_BUILD_LOG.md`, the PCB plans and
`agent_harness/pcb_design/README.md` for context. Many dated PCB directories contain
historical snapshots or trials; they are not alternative fabrication releases.

## Two library paths to check on the laptop

Both PCB-A project copies retain two absolute stock-library entries from KiCad 9:

```text
C:/Program Files/KiCad/9.0/share/kicad/footprints/Package_SO.pretty
C:/Program Files/KiCad/9.0/share/kicad/symbols/Sensor_Energy.kicad_sym
```

If these paths do not exist on the laptop, use KiCad Preferences -> Manage Footprint
Libraries / Manage Symbol Libraries, Project Specific Libraries, to point the
Package_SO and Sensor_Energy entries at the corresponding installed KiCad libraries.
Preserve the library names. Do not run a blanket symbol or footprint replacement.
Embedded board geometry and schematic symbols remain in the saved native files.
The local `${KIPRJMOD}` model references were checked and resolve on the workstation;
standard model references need KiCad's standard 3D libraries installed on the laptop.
The project uses both `KICAD9_3DMODEL_DIR` and `KICAD10_3DMODEL_DIR`. If only KiCad 10
is installed, in Preferences -> Configure Paths set `KICAD9_3DMODEL_DIR` to the
installed KiCad 10 standard 3D-model directory as well. This supplies the older
reference name without changing native files or replacing footprints.

## Local Konnect source changes

The nested development clone is not included as an unusable Git link. Its tracked
source tree, eight modified source files, and seven authored untracked notes/fixtures
are preserved in:

```text
PCB/_konnect_identity_repair_20261014/konnect-source-portable.zip
PCB/_konnect_identity_repair_20261014/konnect-source-portable.json
PCB/_konnect_identity_repair_20261014/konnect-local-changes.patch
```

The ZIP contains current source and licenses, not compiled tools, Git internals,
test lock state or build outputs. Extract to a separate directory to recover the
development source. The JSON records its upstream baseline and file hashes; the
patch records the tracked changes relative to that baseline. Installing or building
the MCP on the laptop remains a separate tool-setup step.

## What is intentionally local

Editor lock files, view preferences (`.kicad_prl`), footprint caches, nested tool
history repositories (`.history/`), automatic
KiCad backup folders, `.bak` files, Python/build outputs, scratch `tmp/` files and
downloaded protoc build tools are excluded. No local files were deleted for this
handoff. Manual design snapshots and CAD source/history remain included.

Account credentials, SSH private keys, machine-wide Codex settings and installed
MCP executables are not part of the repository. Re-authenticate and configure tools
on the laptop as needed; repository agent definitions, skills and harnesses are
included. The laptop can open and edit the KiCad project without Codex or an MCP.

## Validation and unfinished work

The transfer check preserves native file bytes and checks that the latest board
and its local dependencies are included. It does not qualify the electrical design,
component fit, routing, current capacity, thermal behavior or manufacturing outputs.

Source-only checks run for this checkpoint:

- `python -B agent_harness/software/validate_harness.py`: PASS.
- `python -B agent_harness/software/run_static_contract_checks.py`: PASS.
- `python -B agent_harness/software/validate_engineering_team.py`: PASS.
- `python -B -m unittest discover -s agent_harness/software -p test_validate_engineering_team.py`: 15 tests, PASS.
- `python -B agent_harness/software/validate_context_memory.py`: FAIL; 24 recorded source hashes are stale.
- `python -B -m unittest discover -s agent_harness/software -p test_validate_context_memory.py`: 15 tests, two failures caused by the stale source snapshot.

The stale context snapshot is retained for review rather than silently rebaselined.
No robot runtime, hardware motion, safety reset, flashing or energizing was performed.
Continue with manual placement/routing, then fresh electrical and layout checks;
the handoff does not imply the board is ready to manufacture.
