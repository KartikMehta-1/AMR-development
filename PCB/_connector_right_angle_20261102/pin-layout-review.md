# Independent J8/J10 right-angle pin-layout review

2026-11-02. Review-only; this report is the sole assigned write. No native design, UI or model changes.

## Findings and recommendation

Conditional GO for a custom PROJECT_DEFINED right-angle footprint retaining the existing numbered pad grid; NO-GO for blind assignment of the stock horizontal IDC footprint or a claim of qualified factory/ribbon numbering.

1. **Mapping risk:** Connfly DS1013 Rev G, 2018-08-24, does not number its contacts. It establishes two 2.54 mm rows, 1.02 mm recommended PCB holes and the R/A mechanical form, but does not establish a DS1016 cable-conductor-to-project-pin mapping. Preserve all 60 logical pin/net assignments and label numbering explicitly PROJECT_DEFINED. Physical mating, key and continuity remain HOLD.
2. **Confirmed stock mismatch:** MCP inspection of both stock `Connector_IDC:IDC-Header_2x10_P2.54mm_Horizontal` and `2x20` shows pad 1=(0,0), 2=(2.54,0), 3=(0,2.54), 4=(2.54,2.54); body/mating direction is +X. Rotating this footprint -90 degrees to put the long direction along +X and mouth along -Y puts pad 2 at (0,-2.54), opposite the current project's (0,+2.54). A rotation alone cannot preserve both the project's row mapping and required mouth direction. Stock drills are 1.00 mm, not the maker's recommended 1.02 mm. Stock body dimensions are generic, not exact Connfly qualification.
3. **Key datum risk:** The existing custom vertical descriptions explicitly put the key slot on local +Y. That vertical wall convention cannot simply be retained as a +Y mark in the right-angle plan view. The right-angle key must be identified on the mating aperture's physical upper/lower wall, with a top/side/mating view. Do not infer cable stripe or harness pin 1 from the PCB square pad alone.

## Defensible project coordinate contract

For pair index k=0..9 (J8), or k=0..19 (J10): odd pin 2k+1=(2.54k,0), even pin 2k+2=(2.54k,2.54), in footprint-local millimetres. Keep existing 1.7 mm pads, 1.02 mm holes and pad-number-to-net assignment unless a separately reviewed manufacturing requirement changes them. Pin spans are 22.86 and 48.26 mm; maker body lengths A are 33.00 and 58.40 mm, centered longitudinally on those spans (nominal end extension 5.07 mm).

Make mating direction local -Y. At board rotation 180 degrees, this becomes global +Y toward the bottom edge. The odd tail row at y=0 is nearer the outward direction; the even tail row at y=+2.54 is inward. For the usual uncrossed two-level right-angle contacts, the outward/shorter tail row corresponds to the lower mating-contact row and the inward/longer tail row to the upper row. This is a geometric implementation recommendation, not an independently qualified Connfly contact assignment: confirm it against a sample/sectioned drawing and cable continuity before harness release.

The manufacturer's R/A side view and its 2.9 mm datum must control body/bend offsets; do not rotate the vertical 9.1 mm body rectangle flat and assume a correct seat. The plan body's transverse extent, seating height, aperture and connector insertion envelope need the mechanical worker's dimensioned derivation. No exact transverse body or key-wall location is accepted by this review alone. Keep the plugged socket, strain relief, ribbon bend and withdrawal space separate from the header body/courtyard.

## Evidence and checks

- Saved board SHA256 independently read: `4C572105482542056DEB5680BBD6077ABA764FFC84CB9B8010E927602AB7F7F3`.
- Read selection packet `PCB/_connector_right_angle_20261102/selection.md` and inspected cached manufacturer drawing `PCB/_cost_migration_20261030/evidence/connfly-ds1013-0.png`, Rev G. Primary source: https://en.connfly.com/static/upload/file/pdf/DS1013.pdf .
- Konnect `list_toolboxes`, then read-only `get_footprint_info(include_pads=true)` on both current custom vertical libraries and both stock horizontal libraries. Custom J8/J10 grids, 20/40 pad counts, 1.7 mm pad size and 1.02 mm drills agree with the packet; J10 last pair is pins39/40 at x48.26.
- `python agent_harness/software/validate_context_memory.py`: FAIL for stale listed sources. Relevant current review role/skills were reread; snapshot hashes were not rewritten.
- No changed native footprint exists in this gate; post-migration 60-pin net preservation, pad UUID/position preservation, DRC, rendered board/schematic and 3D geometry checks remain pending with the primary owner. No schematic visual gate is claimed.

## Next handoff

Primary owner: use explicit project numbering in the custom right-angle library, preserve all numbered pads and nets, and obtain final native-source comparison after implementation. Mechanical worker: document aperture key wall, contact-row height and R/A side datums in matched model/footprint views. Harness owner: retain a keyed mating-view drawing and end-to-end continuity table before accepting a cable. Existing contact-current, warm-harness, mechanical, electrical and fabrication holds remain open.
