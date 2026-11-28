# PCB-A via guidance — 2 November 2026

Guidance for manual layout; no native settings changed by this note.
Saved project readback currently sets every netclass to 0.60 mm via diameter
and 0.30 mm hole. Minimum constraints match these dimensions. Power transitions
are not qualified by these defaults or by the UNSIZED class track widths.

## Choosing and placing vias

- Prefer ordinary plated through vias on this four-layer prototype. They pass
  through the board but connect only to copper on the same net; clearance keeps
  them separated from other nets. Blind/buried/microvias are not required here.
- Diameter means the copper land outside the hole; drill/hole is the opening.
  A nominal 0.60/0.30 pair has a 0.15 mm radial ring. A 0.80/0.30 pair gives
  more ring margin where space permits, but is not automatically a power rating.
  Confirm PCB Power's finished-hole versus drill-tool convention before release.
- Place a return via close to the SMD ground pad or decoupling-capacitor return,
  using short copper. Several nearby pads may share a suitable local ground
  area and multiple vias; every pin does not automatically need its own via.
  Plated through-hole component pads already provide layer connections when
  the same-net zones connect properly.
- Keep main/drive/USB power corridors on one outer layer where practical.
  When changing layers, size a via array and its copper feed together for
  current, plating, temperature, drop and fault duty. Do not rely on a blanket
  one-amp-per-via rule or funnel an array through one thin trace. The common
  PACK_NEG return also carries aggregate current.
- Preserve converter input/return loops, quiet feedback and Kelvin sense
  origins. Follow each IC's layout drawing for thermal/PGND vias rather than
  scattering ground vias indiscriminately. Do not enlarge the SW-node area
  unnecessarily or route quiet signals across gaps in their return plane.
- Keep ordinary open vias out of SMD solder lands. Via-in-pad requires a
  deliberate manufacturer/assembler-approved fill/cap/paste process. Thermal
  via patterns may have specific maker instructions.
- Assign the correct net, refill zones and inspect actual copper connections.
  A nearby hole, hidden ratsnest or same colour does not prove connection.

## KiCad procedure

1. Start routing from the intended pad with X; the route inherits its net.
2. Press V to insert a through via, place it, then finish/escape the route.
   KiCad uses the active via-size setting and active layer pair. A through via
   can still connect a same-net In1.Cu plane even when the pair is F.Cu/B.Cu.
3. Hover the via and press E to verify its net, type and diameter/hole.
4. Press B to refill zones; inspect the return connection and run DRC.

For ground, start at a PACK_NEG pad rather than guessing the hierarchy's exact
net spelling. Never assign a positive-rail via to PACK_NEG to remove ratsnest.

## Current primary references

- [KiCad 10 routing and vias](https://docs.kicad.org/10.0/en/pcbnew/pcbnew.html#routing_tracks_and_vias):
  through vias, active size/pair, V and free-via behaviour.
- [PCB Power rigid capabilities](https://www.pcbpower.com/technology/technical-capabilities-rigid-pcb):
  inner annular ring minimum 0.125 mm based on tool size, outer 0.10 mm,
  and published hole copper >=0.020 mm. These are supplier capabilities,
  not acceptance of this particular via definition/stackup.
- [TI TPS56837 datasheet, section 7.4](https://www.ti.com/lit/ds/symlink/tps56837.pdf):
  local input/output/PGND layout, sufficient vias and quiet feedback routing.

No fixed power-via count, operating-current rating, fabrication release or
hardware validation is established by this guide.
