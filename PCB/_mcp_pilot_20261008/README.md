# KiCad MCP setup and isolated readability pilot

Date: 2026-10-08. This is a tooling experiment, not a released PCB revision.

## Installed and configured

- Upstream: https://github.com/mixelpixx/KiCAD-MCP-Server, MIT, `stable`.
- Version 2.8.2; commit `670d2a9c48e1588f2e07edaf656b5e301fc55a50`.
- Install: `C:/Users/Kartik/.codex/tools/kicad-mcp`.
- Node 22.22.3; KiCad 9.0.6; isolated venv based on KiCad Python 3.11.5.
- Installed with `npm ci --ignore-scripts --no-audit --no-fund`,
  `npm run build`, and venv `pip install -r requirements.txt`.
- Venv inherits KiCad's system packages for pcbnew, but `PYTHONNOUSERSITE=1`
  excludes unrelated user packages. Final `pip check`: no broken requirements.
- Global Codex server name: `kicad`; 18 verified schematic tools enabled,
  rather than all 244 registered tools. No live GUI driver or automatic editor
  reload is enabled. The failed `lint_schematic_cosmetic` tool is NOT enabled.
- Existing Codex configuration hash-verified backup:
  `C:/Users/Kartik/.codex/config.toml.before-kicad-mcp-20261008`.
  Other settings/connections are semantically unchanged; Codex serialized an
  empty node_repl argument list as omitted, which is equivalent.
- The active chat's native tool catalog has not hot-reloaded. Restart Codex
  and verify the `kicad` connection to load the new tool set. Today's experiment
  used a real SDK stdio MCP client: initialize, tools/list and tools/call.
  It did not call the Python backend directly or pretend native tools were loaded.

## Pilot and verified results

`baseline/` and `project/` were copied from the saved working project. All 14
baseline files were hash-verified. No schematic/PCB editor or lock was present.
Only `project/06_regulators_logic.kicad_sch` changed. The working project's
14 files still match baseline hashes exactly.

Read-only MCP component inspection and dry-run calls passed a source hash check.
Actual tools exercised: component read, cosmetic dry-run/trial, declutter dry-run,
explicit label delete/add, regional/full-sheet image preview, full-root ERC and
native PDF export. Initial tool call raced backend startup; the client now waits
for the server's explicit ready signal before using tools.

Two automatic results were NOT accepted:

- Declutter proposed four changes and a score reduction, but missed the known
  R42/Q6 text-over-symbol failures. Its current geometry model does not account
  for the existing label justification correctly in this case.
- Pin-aware orient_labels changed 17 labels but still produced collisions.
  `automatic-trial-sheet06.kicad_sch` and images preserve that failed trial.
  It was not promoted to the working design; the pilot sheet was restored.

Explicit MCP edits then replaced exactly three local labels at identical anchors:

| Label | Anchor, mm | Final text orientation |
| --- | --- | --- |
| PACK_NEG at R42 | 215.9, 123.19 | 270 degrees, right/bottom |
| PACK_NEG at C32 | 204.47, 121.92 | 270 degrees, right/bottom |
| USB_HUB_EN_UVLO at Q6 | 232.41, 144.78 | 270 degrees, right/bottom |

The add-label tool regenerates these three UUIDs and uses 1.27 mm font, rather
than their original 0.762 mm font. These are deliberate presentation differences.
All other native source objects remain equivalent after numeric normalization;
component values, references, footprints, libraries, wires, junctions, no-connects,
symbol/pin placement, hierarchy, label names and electrical anchors are unchanged.

- Exact full-root component identity/net membership comparison: PASS,
  195 components and 135 nets.
- Before/after native full-root ERC: 0 / 0; MCP ERC also reports zero.
- Final region and native Sheet 06 page inspected: the three targeted label/body
  collisions are resolved and the enlarged labels fit without clipping.
- Overall visual gate: still FINDINGS. This does not resolve other pre-existing
  Sheet 06 collisions, root routing or the remaining sheets. Other pages were
  electrically checked through the root, not visually accepted in this pilot.

Final preview: `targeted-usb-control.png`; full native Sheet 06 rendering:
`targeted-native-sheet06.png`; root PDF: `after.pdf`. The older `after-*` PNGs
are failed automatic trial outputs, NOT the final targeted result.

## Reproducible software-only checks

From `D:/Kartik/Projects/AMR`:

```powershell
node PCB/_mcp_pilot_20261008/mcp_pilot.mjs inspect
node PCB/_mcp_pilot_20261008/mcp_pilot.mjs targeted
node PCB/_mcp_pilot_20261008/mcp_pilot.mjs verify
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch export netlist --format kicadxml -o 'PCB/_mcp_pilot_20261008/after.xml' 'PCB/_mcp_pilot_20261008/project/AMR_Power_Safety_A.kicad_sch'
& 'C:/Program Files/KiCad/9.0/bin/kicad-cli.exe' sch erc --format json -o 'PCB/_mcp_pilot_20261008/after-erc.json' 'PCB/_mcp_pilot_20261008/project/AMR_Power_Safety_A.kicad_sch'
& 'C:/Users/Kartik/miniconda3/python.exe' PCB/_mcp_pilot_20261008/verify_pilot.py
codex mcp get kicad --json
```

The test script is restricted to its adjacent `project/` copy. It is not a
working-project repair command. JSON tool call logs and inventory remain here.
No automatic upstream update, firmware changes, circuit rating changes, PCB trace
layout, robot startup, energizing or hardware acceptance was performed.

## Next owner/action

User reviews the pilot image. Coordinator verifies the native Codex MCP connection
after restart, then scopes one sheet's precise repairs at a time with editor-closed,
fresh-backup, exact connectivity/ERC and rendered visual checks. Do not use bulk
automatic orientation as an acceptance gate. Existing broader wiring safeguard
rejections were not bypassed with this server.
