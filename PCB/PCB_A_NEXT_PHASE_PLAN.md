# AMR PCB next-phase plan

Date: 2026-10-09
Mode: accepted sequence; Kartik subsequently authorized source-only progress as
far as possible. No purchasing, fabrication release or hardware operation authorized.

## Next milestone

Make **PCB-A layout-ready**, then develop its physical placement and routing.
Keep the existing schematics and approved PCB-A/B/C architecture; do not restart.
Retain the Nucleo-F401RE, MDD20A and converter-module-first approach.

Current checkpoint: final layout-readiness source verification records 195
components, 135 named nets and zero ERC findings. Root redraw preserves exact
connectivity/hierarchy and passed independent bounded visual review. D10's
incorrect voltage caption is corrected; the part was not substituted. All other
baseline native changes are excluded by the checker. Latest Sheet 06/07 local
wiring retains its previous review evidence; final Sheet 06 caption was freshly
inspected. These checks do not qualify device ratings, safety or fabrication.
Older context handoffs still mention 24 ERC findings: use the current build log
and verified source, not that superseded count.

Canonical inputs:

- [Build log](PCB_A_KICAD_BUILD_LOG.md)
- [Approved control architecture](PCB_CONTROL_ARCHITECTURE.md)
- [Current connector contracts](PCB_A_CONNECTOR_PLAN.md), especially the P4 section
- [Device power budget](PCB_A_DEVICE_POWER_BUDGET.md)
- [PCB-C panel plan](PCB_C_OPERATOR_PANEL_PLAN.md)
- [Latest source verification](./_layout_ready_20261008/final-verification.json)
- [Prioritized layout issue register](PCB_A_LAYOUT_ISSUE_REGISTER.md)
- [Actual-part candidate review](PCB_A_PART_SELECTION_REVIEW.md)
- [Relay/driver selection pass and open qualification gates](PCB_A_RELAY_DRIVER_SELECTION.md)
- [Placement constraint brief](PCB_A_PLACEMENT_CONSTRAINTS.md)
- [Battery evidence, R1 correction and power-path screens](PCB_A_BATTERY_POWER_PATH_REVIEW.md)
- [Exact-part maps, India sourcing and five-wire monitoring reservation](PCB_A_INDIA_PARTS_SELECTION.md)

2026-10-09 selection progress: K1 map closed at manufacturer-drawing level;
CP/CPH Form-A geometry and K5 practical sourcing still open. Complete connector
assemblies and conditional TDK converter choices are now researched. First
close physical pad/cavity numbering and complete India harness sourcing, then
carrier/hub/module identity, low-input/thermal and support-circuit checks.
Only then serialize native physical-part edits with fresh backup/netlist/ERC
and visual review. All14 native files remain byte-identical to the battery
checkpoint; fresh195 components/135 nets/ERC0. Future five-wire battery
monitoring is a requirement reservation, not a new populated circuit.

Completed in the continuation: root presentation/source closure, final-source
component inventory, native fuse-reference reconciliation, bounded independent
electrical/safety review and preliminary exact U9 footprint. The latter remains
unassigned, pending independent drawing/process qualification. Phase 2 is in
progress; no physical PCB placement or routing has begun. The existing PCB file
is still empty. Remaining actual-part/endpoint evidence blocks footprint freeze.

## Sequence and completion gates

| Phase | Work and deliverable | Completion gate |
| --- | --- | --- |
| 1. Close the schematic draft | Repair root-sheet presentation; create a single prioritized parts/interface issue register; reconcile current native fuse references with historical tables. | Fresh root/child visual review and ERC; presentation edits preserve connectivity. Every unresolved item has a status and next owner. |
| 2. Qualify circuits and select real parts | Resolve power budgets, protective paths, actual relay/module/connector selections and inter-board endpoint requirements. Produce a provisional BOM backed by datasheets and identified measurements. | No layout-critical part or interface is an unexplained placeholder. Ratings and unresolved measurement assumptions are explicit. Independent review of consequential power/safety interfaces. |
| 3. Assign and verify footprints | Match selected packages, terminal numbering, polarity, mounting holes and module interfaces to native symbols/footprints. | BOM, symbol and footprint pin maps agree; actual purchased/retained module dimensions are checked. No duplicate coil/contact purchasing entries. |
| 4. Agree packaging and place PCB-A | Establish board envelope, mounting, connector access, converter cooling and manufacturer-supported stackup. Update PCB from schematic and develop a placement-only floorplan. | Mechanical/3D and high-current-path review passes; major parts and inter-board connectors fit. Stackup/copper assumptions are documented. |
| 5. Route and review PCB-A | Route rated current paths, returns, regulator loops, Kelvin sensing and signals; complete silkscreen and test access. | DRC, electrical/current/thermal, mechanical and fabricator-specific checks completed; any exceptions are documented and reviewed. |
| 6. Prototype and validate | Prepare manufacturing outputs and a staged acceptance procedure; human approves release. Perform separately authorized supervised bench checks before robot integration. | Recorded power/protection/thermal/measurement and emergency/restart results; software permission behavior validated before motion on the revised architecture. |

Phases 1 and early part research in Phase 2 can overlap. Preliminary packaging
studies can use clearly marked envelopes, but do not freeze placement, board
outline or routing around unselected high-current parts or unknown modules.

## Phase 2 priority list

Start with the battery-to-load current paths, not small passive footprints.

1. **Sheet 01: battery entry and master switching.** Verify battery operating
   voltage limits and actual BMS limits; choose the main fuse/holder, XT60
   implementation, DC-rated master relay and coil supply/driver/flyback parts.
   Assess downstream inrush and whether the provisional precharge option is
   needed. Replace conceptual coil/contact representations with a pin-complete,
   verified physical-part representation without changing approved behavior.
2. **Sheets 02-04: branch fuses and drive/arm emergency paths.** Select holders,
   relay/contact ratings and connectors against measured or justified load
   envelopes. Resolve F8's current DNP status before populating the USB branch.
   Verify the mushroom's actual NC/auxiliary contact configuration, panel
   mechanical mounting and coil/dropout behavior. Separate safety claims from
   the auxiliary-status cable diagnostic; it does not prove power contacts opened.
3. **Sheet 06: converters and protection.** Confirm the exact Orin carrier and
   permitted input before selecting MOD2. MOD3's 5 V / 8 A is a qualification
   target, not established converter or hub capacity. Check arm XL4016 capacity,
   converter startup/thermal behavior, U5/U6 limits and U9 current-limit/UVLO/
   fault behavior, populated values, package/pin maps and load capacitance.
   Verify USB backfeed prevention at the chosen hub/interface.
4. **Sheet 05 plus related sensing blocks: monitoring.** Confirm shunt values,
   dissipation, pulse ratings, Kelvin connections, INA226 addresses/supply/bus
   requirements, divider ranges and filtering. Individual motor current sensing
   remains on PCB-B, adjacent to the motor-driver interfaces.
5. **Sheet 07 and PCB-B/C endpoints: interfaces.** Freeze keyed connector parts,
   pin assignments, wire ratings and powered-off defaults. Select the panel-data
   physical layer and endpoints; qualify STM reset and emergency-status input
   conditioning. Verify the exact Orin power-button interface rather than treating
   its DNP dry-contact reservation as a finished shutdown/wake solution.

Keep exact part number, reference(s), quantity, supply domain, rating evidence,
footprint/pin map, supplier evidence, DNP status and open qualification item in
one BOM/issue register. Look up current primary documentation when selecting
parts; this plan does not nominate unverified purchase parts.

## Board order and owners

- **PCB-A first for detailed physical design.** Electrical specialist owns circuit
  closure, BOM, footprints and layout. Coordinator maintains the issue register
  and keeps shared interface edits serialized.
- **PCB-B/C interfaces now, full layouts later.** Embedded specialist checks
  controller/reset/current-sensor endpoints; PCB-C panel selection closes display,
  switches, indicators and mechanical requirements. Do not wait until PCB-A is
  routed to discover an incompatible connector or signal voltage.
- **Mechanical specialist at floorplan.** Confirm enclosure/chassis dimensions,
  holes, harness paths, module height, cooling and panel actuation loads.
- **Focused independent safety/electrical reviews at closure and release.** Avoid
  repeated full-team reviews of simple presentation changes.
- **Firmware/Orin/UI implementation remains deferred as requested.** Record boot,
  reset, stale-link, emergency and fresh-enable contracts now. Implement and test
  them before using the revised hardware for motion.

The clean panel remains main ON/OFF, emergency mushroom, STM reset and Orin
graceful power control. UI drive/arm Enable/Disable changes motion permission,
not actuator power. Emergency release may restore actuator power, but motion
must remain disabled until a fresh UI Enable. USB remains normally ON and
returns ON after STM reset. Neither ERC nor a drawing note implements these
software requirements.

## Physical-design constraints to establish

Confirm maximum board envelope, connector direction/access, mounting holes,
module footprints/heights and cooling before final placement. Check the selected
fabricator's available stackup, copper and assembly capabilities; the existing
four-layer proposal is not a frozen manufacturing stackup. Validate whether main
current paths need studded terminals/busbars instead of ordinary PCB tracks.
Keep sensitive measurement routing away from switching/high-current loops.

## First working session

2026-10-09 continuation completed installed front-label evidence and scoped
Sheet01 R1 change100 ohm->4.7k with updated explanation, backed-up source,
exact connectivity comparison and zero ERC. Gate heating at14.7 V normal DC
is now bounded without assuming precise low-current zener voltage. No new
physical relay/footprint selected. Charger/BMS uncertainty, actual lower voltage,
warm fuse/loading and cooling constraints remain explicit in the battery review.
Next focus is physical relay pin-map/duty and exact carrier/converter/hub evidence;
do not restart or route unqualified high-current parts. The older unchanged-native
statement below refers only to the preceding relay-selection pass.

Completed: issue register and root source closure, followed by the first
K1/K3/K5 relay/driver selection pass. Conditional CB/CP/CPH candidates improve
coil consumption, but actual load/coil limits, CPH Form A pad mapping, D3 heat
and emergency suppression/contact duty still block native substitution.
Current fresh audit remains 195 components / 135 named nets / ERC zero;
no native part or architecture change in the relay-selection pass.

1. Obtain battery/BMS limits, enclosure temperature and actual load/inrush
   evidence; qualify relay/suppression parts and re-itemize F2/F9.
2. In parallel, close A04 exact retained converter, Orin-carrier and external
   powered-hub identities from labels/revisions and maker documentation.
3. Only then replace conceptual relay/coil pairs with verified physical devices,
   compare every pad/net and BOM, rerun ERC and visually review changed pages.

Any external KiCad edits need a closed editor, no lock and a fresh verified backup.
Measurements, energizing, motion, purchases and manufacturing release need their
own authorization. Prototype checks begin with continuity/polarity and a suitably
current-limited bench supply; no automatic battery hookup is implied.
