# PCB-A Phase 1 electrical placement proposal

**Historical first pilot below.** Its native copy DRC found three new silkscreen warnings. The current revised coordinates are in [electrical-pilot-proposal.json](electrical-pilot-proposal.json) and [electrical-pilot-silk-refinement.md](electrical-pilot-silk-refinement.md). The original coordinates/metrics/hash below document the first trial, not the final refined proposal.

2026-10-17. Proposal only; no KiCad/native, library, schematic, project-rule or shared-document writes by this worker. The primary remains the sole design writer. The seven moves below are a bounded placement pilot, not a final floorplan freeze or permission to route the scattered board.

Canonical board SHA256 checked twice: `a66a48c92734ac0137cbce4112dca64888c50b07bf94f0e7b67bc0a0c4e3ca77`. Source is the matching saved/reopened IPC audit `PCB/_library_partnumber_cleanup_20261014/native-main-reopened-20261017.json`, using `snapshots.before.inventory`, `.pads` and `.graphics`, with 211 footprints and 638 physical pads. It is dated saved-board evidence, not current live-editor readback. Current exported schematic source is `canonical-after-metadata.net`; it has 215 components, 146 nets and 593 memberships. Existing DRC has 474 unrouted, 146 library warnings and four intentional reservations. These baseline findings remain open.

The four board-owned outline segments in `native-main-copper-mask-paste-20261017.svg`, lines 34729 onward, prove the rectangle `(20,20)` to `(260,200)` mm. The IPC audit reports four copper layers. Neither 240x180 size nor four-layer staging establishes a production stackup, mounting design or current rating.

## Floorplan intent and layout-critical holds

| Block | Phase 1 electrical intent | Boundaries before routing |
| --- | --- | --- |
| Battery and protected trunk | Preserve J1 -> external F1 loop -> K1 -> RSH1 -> branch distribution. Place the final heavy-current trunk and returns without passing through quiet measurement areas. | Connector/fuse/relay/shunt footprints and physical-current/thermal evidence still need qualification. No present trunk location is frozen by this pilot. |
| Drive and arm | Keep the hardwired emergency coil/contact paths and their returns independent of UI/software permission. Keep pack/arm Kelvin taps separate from load-current copper at the shunt terminals. | K1/K3/K5, F1/F3/F4/F5/F9, MOD1, RSH1/RSH2 and all connectors remain held. Main/emergency restoration and fresh-enable architecture is unchanged. |
| Orin | Maintain F6 -> MOD2 -> RSH3 -> J4, with C50/C51/C52 input decoupling, C53/C54/C55 output decoupling and R90 enable association from the current source. | MOD2 and its seven support parts remain in outside-outline staging; no blind translation into gaps. A later whole-block placement must reserve real module access/airflow and local return connections. |
| USB supply | Maintain F8 -> MOD3 -> U9 -> RSH4 -> J6. Keep MOD3 input capacitors close to its VIN/PGND lands, output capacitors close to VOUT/PGND, feedback quiet, and U9 transient path compact. | MOD3 and its fourteen support parts remain in outside-outline staging. Preserve four custom lands, 22 mask margins and 12 paste windows. USB OV/startup proposals and their corner holds are separate. No USB data routing is in scope. |
| Logic supply pilot | Reserve the empty lower region approximately x105..160, y153..194 for the seven-part U3 power core, preserving space to its right for thermal spread. All pilot courtyards occupy x107.4..151.45, y155..191.65. | This is a useful pilot in open space. F7 remains at its staged location, about83mm from its nearest pad2 leg to C12.1; input-fuse placement and the complete downstream logic distribution must be resolved before routing. |
| Quiet monitoring and logic | Keep INA226 input filters at the corresponding IC pins; paired Kelvin routes must avoid switching copper and high-current returns. U4/C16/C17, protected branch ICs, sense dividers and test points are separate future bounded groups. | Existing placements are not their final floorplan. Do not use a shared ground net alone to infer which capacitor belongs to which IC. Reserve the lower corridor around y193..196 for a future quiet feedback approach if the final layout retains this pilot. |
| Mechanical and service access | Preserve outline, connector cable access, fuse extraction, supported converter assemblies and all existing mechanical geometry. | No actual mounting holes or corner keepouts are established by this evidence. Keep corner/mounting allocation open; no placement or routing may silently close it. |

This is functional zoning guidance. Only the seven coordinates below are an actionable placement proposal. The 23 parts parked outside the outline remain deliberately unresolved, and the remaining 204 existing footprints are held.

## First pilot allowlist

All positions are KiCad board millimeters; all stay on F.Cu. Angles are absolute final rotations.

| Reference | x | y | deg | Purpose |
| --- | ---: | ---: | ---: | --- |
| U3 | 145.0 | 177.0 | 0 | Regulator pins face the diode/inductor; ground tab faces open area to the right. |
| D10 | 131.5 | 175.3 | 90 | Cathode pad1 horizontally aligns with U3 switch pin2; anode pad2 is above toward input return. |
| L4 | 126.5 | 184.75 | 180 | Switch pad1 faces U3; output pad2 faces C14/C15. |
| C12 | 144.0 | 161.5 | 180 | Input bulk, negative pad2 toward D10 anode return. |
| C13 | 137.4 | 169.8 | 180 | Input HF bypass above U3 input-pin region. |
| C14 | 113.4 | 184.75 | 180 | Output bulk, positive pad1 toward L4 output. |
| C15 | 117.4 | 184.75 | 270 | Output HF bypass between L4 output and C14. |

Machine-readable allowlist and prerequisites: [electrical-pilot-proposal.json](electrical-pilot-proposal.json), SHA256 `e84209c3e421782b8aec56beda8991622d72955be350345b0ac75d87d60a87ba`.

Exact exported association, not inferred from ground:

- `/Branch Fuses{slash}LOGIC_CONV_FUSED_POS`: F7.2, U3.1, C12.1, C13.1.
- `/Regulators Logic/LM2596_SW`: U3.2, D10.1, L4.1.
- `/Regulators Logic/LOGIC_5V`: L4.2, C14.1, C15.1 and U3.4 feedback; also current downstream U4/U5/U6 inputs, C16/C20/C22, R28.1 and TP8.1, which are not moved.
- `/Arm Safety{slash}PACK_NEG`: U3.3 including tab, U3.5, D10.2, C12.2, C13.2, C14.2 and C15.2. Do not create a new return net or split it implicitly.

U3's proposed pads are pin1 `(137.35,173.6)`, pin2 `(137.35,175.3)`, ground pin3 `(137.35,177)` plus tab `(146.5,177)`, feedback pin4 `(137.35,178.7)` and ground pin5 `(137.35,180.4)`. D10 pads are cathode `(131.5,175.3)` and anode `(131.5,160.06)`. L4 pads are switch `(132.05,184.75)` and output `(120.95,184.75)`. C12 pads are positive `(144,161.5)` / negative `(139,161.5)`; C14 pads positive `(113.4,184.75)` / negative `(109.9,184.75)`.

## Geometry assessment

Read-only PowerShell coordinate analysis loaded the exported JSON and proposed JSON with `Get-Content -Raw | ConvertFrom-Json`. For each F.CrtYd circle, radius was derived from its center/edge pair; rectangles, segments and polygons used their explicit points. Local graphics were transformed using `x'=x*cos(a)+y*sin(a)` and `y'=-x*sin(a)+y*cos(a)`, then conservatively bounded. All 211 footprints have courtyard evidence. Each pilot envelope was compared with all 210 other envelopes: 1470 ordered comparisons, zero overlaps, seven of seven contained in the proven outline. Computed bounds:

| Reference | xmin | xmax | ymin | ymax |
| --- | ---: | ---: | ---: | ---: |
| C12 | 135 | 148 | 155 | 168 |
| C13 | 135.7 | 139.1 | 168.82 | 170.78 |
| C14 | 107.4 | 115.9 | 180.5 | 189 |
| C15 | 116.42 | 118.38 | 183.05 | 186.45 |
| D10 | 128.65 | 134.35 | 158.21 | 177.15 |
| L4 | 118.9 | 134.1 | 177.85 | 191.65 |
| U3 | 134.8 | 151.45 | 171.35 | 182.65 |

Minimum pilot courtyard separation is0.45mm U3/D10. Other nearest pairs: C14/C15=0.52mm; C15/L4=0.52mm; C13/U3=0.57mm; C12/D10=0.65mm; L4/U3=0.70mm. Nearest held courtyard separation is5.875mm C12 versus TP14/TP19. The conservative bound for MOD1's two separate courtyard rectangles is x26.525..93.065/y161.625..192.075; it does not overlap this pilot. Smallest outline margin is8.35mm below L4. These are nominal courtyard results, excluding connector insertion, capacitor venting, airflow or assembly-tool access.

A second calculation transformed actual exported front-copper pad centers and rotated size envelopes. It compared 10,108 pilot-to-other-footprint different-net pad-AABB combinations. No result is below the existing0.2mm default; minimum is1.275mm between C15.2 and L4.2. This is a conservative independent envelope screen, not a native clearance/creepage or custom-polygon DRC claim. The first calculation attempt had a PowerShell array-expression error; a corrected run used point objects, stop-on-error and double-precision gap calculations. Only the corrected results above are relied upon.

Pad-center distances are proximity proxies, not trace lengths or loop-inductance qualification:

| Connection | Baseline mm | Proposed mm |
| --- | ---: | ---: |
| U3.2 to D10.1 | 35.816895 | 5.850000 |
| U3.2 to L4.1 | 19.227649 | 10.834782 |
| C13.1 to U3.1 | 65.380906 | 3.929377 |
| L4.2 to C14.1 | 66.597442 | 7.550000 |
| L4.2 to C15.1 | 78.747803 | 3.674915 |
| C12.1 to U3.1 | 22.212458 | 13.806973 |

The axial15.24mm D10 remains a compactness constraint. C13 is close by the3-5mm general guidance but is not within the PCB skill's2mm pad-center preference. No final minimum-area hot-loop claim is made. Keep switching copper confined, join the capacitor/diode/U3 power returns locally with a continuous ground reference, and take feedback from the output-capacitor positive node using a quiet approach away from switch copper. Actual widths, layers, return topology and thermal copper are still to be designed.

TI's [LM2596 datasheet Rev.G, section9.4](https://www.ti.com/lit/ds/symlink/lm2596.pdf) requires close components, short power connections and deliberate grounding; it also requires appropriate capacitor ESR/ripple and diode thermal selection. This proposal improves the staging geometry without establishing those qualification results. Selected source identities remain LM2596SX-5.0/NOPB, SRP1265A-330M, SB560-E3/54, UPW1V681MHD, UPW1C221MPD and C0805C104K5RACTU. No substitutions are proposed.

## Checks, limitations and next handoff

- `Get-FileHash -Algorithm SHA256` on canonical board: PASS twice, matches packet identity. Proposal JSON reads successfully and hash recorded above.
- `git status --short --untracked-files=all`: first attempt refused dubious ownership. Re-run with process-local `git -c safe.directory=D:/Kartik/Projects/AMR status --short --untracked-files=all` succeeded; many pre-existing user changes/untracked artifacts are preserved. No global Git configuration was changed.
- `python agent_harness/software/validate_context_memory.py`: FAIL, stale listed snapshots include electrical role/skill, PCB documents/native schematics and other evolved sources. Current electrical role/skill, build log, architecture, power/connector documents and matching exports were inspected. No hashes/memory/permissions were rewritten.
- Source-only geometry screen: PASS for the proposed seven-ref nominal envelopes and pad clearances as detailed above. Exported netlist/BOM confirms associations, identities and polarity.
- Native placement score, live readback, new DRC, save/reopen preservation, render, simulation and hardware: NOT performed by this read-only worker. Baseline DRC was inspected only. Parent is handling a fresh live copy.

The primary reports a native dry-run `held=[]` for the fresh211-footprint copy; this resolves the current locked-reference gate by coordinator evidence. Next: primary checks source identity, applies only the allowlist to the disposable live copy, verifies exact observed poses/layers and rigidly transformed local geometry/pad IDs/nets/graphics, runs resulting placement score and native DRC, saves/reopens and checks the204 held references. No canonical apply should follow an incomplete or worse copy result. Any extra move returns for a newly bounded proposal.

The pilot is geometrically feasible for later deliberate routing, conditional on those native checks and the subsequent full logic-path placement review. Current/bus/fuse sizing, battery/BMS margins, fabricator stackup/copper/drills, U3 thermal and stability, C14 ESR/ripple, D10 lead-mounting loss, converter corners, module/mount/service access, safety implementation gaps and physical acceptance remain unverified. No electrical/hardware release follows from this proposal.
