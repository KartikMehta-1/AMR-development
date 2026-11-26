# USB 5 V converter daughtercard — engineering draft

2026-10-13 packaging decision: Kartik approved integrating this converter module
and local support circuit directly into PCB-A. This standalone project is retained
as a development/test/reference design, NOT a mandatory final daughtercard.
Its J1/J2 headers and separate-board mounts are not imported into the final PCB-A
converter circuit. [Integration status](../../docs/agentic/work/pcb-a-direct-converter-integration-20261013.md)
records applied source/board work; all electrical/physical holds below remain.

Updated2026-10-13. Open `USB_5V_Daughtercard_DRAFT.kicad_pro` in KiCad9.
This is a separately editable supported converter assembly for PCB-A MOD3,
not a replacement for its four-pin power interface and not a released board.

The native schematic has17 electrical components and12 nets, including three
intentional isolated NC pin nets. Its nominal70×95mm four-layer PCB contains
21 footprints/70 pads:17 electrical parts plus four board-only mounting holes,
62 numbered electrical pads and eight NPTH holes. There are no tracks, vias or
zones. Four-layer intent is not a qualified stackup or copper/current rating.

## Connection and ownership

PCB-A F8 fused battery output → J1.1; common return → J1.2.
J2.1 raw regulated output → PCB-A U9 input; J2.2 → common return.
The existing downstream path remains U9 → RSH4 → J6/hub. NEVER connect this
raw output straight to the hub or bypass U9, F8 or the shunt. Converter enable
is local, tied to its input; STM service cycling remains through PCB-A U9/Q6.
No new MOD3 signal pin or auxiliary8A output has been allocated.

J1/J2 are Phoenix1720796 nominal six-solder-leg/two-potential headers; each
electrical pole has three physical solder legs. Their external1777833 mates,
coding, harness, strain relief and support are separate assembly items. The
same-family wrong-mate hazard is NOT resolved by writing IN/OUT on the board.
All returns are common/non-isolated; the five-wire battery connector is not used.

## Electrical parts

| References | Candidate/value | Function |
| --- | --- | --- |
| U1 | TPSM63610RDFR | Raw22-pin converter module; maker-derived nominal land |
| J1/J2 | Phoenix1720796 | Fused input / raw output interfaces |
| C1 | UPW1H101MPD100µF50V,8mm/P3.5 | Input bulk capacitor |
| C2/C3 | GRM32ER71H106KA12L10µF50V1210 | Local input bypass |
| C4–C7 | GRM32ER71A476ME15L47µF10V1210 | Local output bank; effective capacitance qualification required |
| C8 | C0805C104K5RACTU100nF50V X7R10%0805 | Local output/VLDOIN bypass, NOT an external VCC load |
| C9 | C0805C220J5GACTU22pF50V C0G5%0805 | Feed-forward across the complete upper feedback chain |
| R1/R2 | TNPU100k +249Ω,0.1%5ppm/K0805 | Series upper feedback chain |
| R3 | TNPU24.6k,0.1%5ppm/K0805 | Lower feedback divider |
| R4 | CRCW080515K8FKEA15.8k1%0805 | Nominal1MHz setting |
| R5 | CRCW0805100RFKEA100Ω1%0805 | Bootstrap resistor |

Raw module: VIN1/18 and EN17 connect to fused input; VOUT9/10 and VLDOIN5
connect to local output. VCC6 feeds SYNC_MODE15 only (FPWM selection); it is
not a load supply. R5 connects RBOOT2 to CBOOT3. RT12 feeds R4 to return.
FB8 joins R2/R3/C9; AGND7/11/21/22, PGND19/20 and SPSP14 join common return.
PG13/SW4/NC16 are intentional no-connects. PWR_FLAGs are schematic-only.

## Checked checkpoint

2026-10-13 capacitor continuation: all17electrical references have selected MPNs.
C8 now selects KEMET C0805C104K5RACTU instead of the warned-lifecycle Murata
candidate. Maker exact-specsheet and dated India catalog evidence are in the
[selection note](../_usb_startup_20261013/capacitor_selection.md). Only C8's three
hidden metadata fields changed after verified backup; graph, values, footprints,
UUIDs and the entire board are unchanged.
Current schematicSHA497ff5df2f7d84ffb007317a6e938c0609674acf5f916307ce071fc180af798b;
fresh ERC0/DRC0geometry/0parity/50unconnected. Current
[source checks](../_usb_startup_20261013/cap-source-checks.json) and
[read-only checker](../_usb_startup_20261013/verify_cap_selection.py) verify the
exact permitted delta. The prior fe82127a checkpoint and its independent review
remain historical evidence, not a review of this new C8 SKU. Prior dated helpers
are not generators to overwrite the updated source. Current primary changed-page
visual/source review is recorded in the
[startup work packet](../../docs/agentic/work/pcb-a-usb-startup-20261013.md).
Catalog Active/stock is a dated observation, not a reservation or maker lifecycle
commitment. Effective capacitance, assembly fit/process and physical qualification
remain open; no stock, order or assembled-rating guarantee follows from selection.
See [routing preparation](USB_ROUTING_CONSTRAINTS.md) before changing placement
or adding copper; the maker PDF layout was visually checked, not blindly copied.

- Fresh KiCad ERC:0 findings. Board DRC:0 geometry/text findings,0 parity issues,
  **50 unconnected items**, because routing has not started. No clearance waivers.
- All pad nets, schematic paths,22 raw module pad geometries and12 rounded EP
  paste windows checked; nominal paste coverage about81.84%, not process approval.
- Verified backups precede placement repairs. Four capacitor X positions and
  R4 reference position changed; J1/J2 moved2mm inward/right to keep connector
  courtyards inside the outline. Native circuit and maker land stayed unchanged.
- Independent schematic/source readability PASS was completed for the one-sheet
  converter candidate. Board-preview review is recorded in the work packet.
- [Preview](../_usb_design_20261012/usb-board.png),
  [source checker](../_usb_design_20261012/source-checks.json),
  [work packet](../../docs/agentic/work/pcb-a-usb-design-20261012.md).

## Before routing freeze, integration or operation

The current [RevB primary-OV/control proposal](../_usb_margin_20261013/OV_Revision_B/README.md)
supersedes the older wired-OR proposal but is NOT integrated into PCB-A.
Main R45 remains 33.2 kΩ; do not simply raise backup OVLO. RevB removes the
analogue EN wired-OR leakage terms but leaves accuracy, startup/brownout,
backfeed and dynamic/physical holds. Independent RevB review is pending.
The [startup guard detail](../_usb_startup_20261013/Startup_Detail/README.md)
now illustrates the proposed supervisor/open-drain output stage, replacing the
RevB direct100Ω/33k EN connection. It is still separate and not source-closed;
conditional calculations do not resolve undefined-input/supervisor leakage,
low/open/backpowered rail or fast-fall/reference-settling behavior.
Old Q6/HiZ qualification concerns still apply to the unchanged main circuit;
they are not silently fixed by drawing a separate candidate.
8 A upstream reserve is not a guaranteed 6 A protected hub supply.
Output-bank effective capacitance, layout/hot-loop stability, solder stencil,
thermal-via process, hot copper/module/harness limits, connector fit/coding and
actual hub voltage/backfeed limits need qualification. No fabrication files,
purchase, simulation, energizing or physical acceptance are approved here.
