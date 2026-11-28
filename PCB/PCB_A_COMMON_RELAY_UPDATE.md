# PCB-A approved common drive/arm relay choice

Updated2026-10-10. Approved design selection, NOT purchasing, fabrication or
hardware release. Supersedes K5's earlier CP1aH shortlist, not archived evidence.

Kartik accepted the recommendation to use **two separate Panasonic CP1a-12V /
ACP331 relays**: K3 drive and K5 arm. K1 CB1a-T-P-12V / ACB36101 remains a
conditional master candidate. J2 drive and J3 arm retain different mechanically
incompatible connector families; power branches and relays do not merge.

## Function and physical map

Both actuator relays use the same four-leg CP candidate. The arm contact still
switches7.5V; its battery-fed nominal12V coil is separate. PCB-A owns relays
and drivers, PCB-C the mushroom contacts. No UI, restart, power-inhibit,
firmware or connector pin-allocation behavior changes.

These are PROJECT pad IDs, not Panasonic automotive numbers. Top-view KiCad
positions derive from bottom COM datum using (-X,-Y).

| Pad / function | Top-view centre mm | K3 drive net | K5 arm net |
| --- | --- | --- | --- |
| 1 / coil positive | -2.7,4.5 | DRIVE_ESTOP_OK_POS | ARM_ESTOP_OK_POS |
| 2 / coil low | -8.7,4.5 | K3_COIL_LOW | K5_COIL_LOW |
| 3 / COM | 0,0 | DRIVE_FUSED_POS | ARM_7V5_UNSW_POS |
| 4 / NO | -10.7,0 | DRIVE_SW_POS | ARM_RELAY_OUT_POS |

Both CP relays have four legs, no NC and no duplicate NO. Use the unassigned
`_physical_maps_20261009/Candidates_REVIEW_ONLY.pretty/Panasonic_CP1a_ACP331_REVIEW_ONLY.kicad_mod`
for both candidates, not CPH. CP contact openings are0.9 by2.0mm; coil holes1.3mm.
Copper, tolerances, sample fit and current drawing revision remain qualification
gates. Preserve the historical five-leg CPH candidate and its correct0.9 by2.5mm
vertical openings; DO NOT modify it to CP geometry. The old CP/CPH preview is
not the newly approved pair.

Native integration completed2026-10-10: K1/K3/K5 now each use ONE four-pin,
two-unit symbol (A contact / B coil). L1-L3 are retired representations, not
separate purchased inductors. All135 named nets and normalized memberships
are preserved;192 components/ERC0. Footprints remain blank and unqualified.
See [switching/suppression review](PCB_A_RELAY_SWITCHING_SUPPRESSION_REVIEW.md).

## Coil budget change

Manufacturer inputs: CP225ohm +/-10% at20C, old CPH320ohm, K1 CB103ohm.
Calculate I=V/R and P=V squared/R at fixed reference resistance.14.7V is the
provisional normal CV-upper scenario, not a verified pack/transient maximum.

| Screen | At12V nominal resistance | At14.7V nominal resistance |
| --- | ---: | ---: |
| Each CP coil | 53.333mA /0.640W | 65.333mA /0.9604W |
| K5 increase over old CPH | 15.833mA /0.190W | 19.396mA /0.2851W |
| F9 two CP coils only | 106.667mA /1.280W | 130.667mA /1.9208W |
| K1 CB plus two CP coils only | 223.172mA /2.6781W | 273.385mA /4.0188W |
| All three coils, resistance -10% | 247.968mA /2.9756W | 303.761mA /4.4653W |

At14.7V F9's two coils with -10% resistance screen145.185mA /2.1342W.
K1 belongs to F2, NOT F9. With three nominal4.7k feeds and ideal12V clamps,
total input screen is4.0441W, including F9 share1.9377W, before LEDs/status/
monitor loads. The ideal-clamp figure is not a validated low-current zener
model. Neither this screen nor the old5W allowance qualifies F2/F9, panel
contacts or the thermal budget. No fuse values were changed.

## Remaining gates and next action

- Qualify7.5V arm low-load switching, servo/input capacitance and backfeed;
  drive inrush/regeneration and actual DC interruption. CP's minimum-load
  reference is1A at14V/20C, not proof of7.5V duty.
- Review Q4/D7 suppression energy and release with the increased coil current;
  mushroom DC interruption includes inductive stress. Hot pickup at loaded
  coil voltage, cold/tolerance current and enclosure heating remain open.
- Confirm relay/connector assembly orderability and sample fit. Earlier India
  stock observations remain dated leads, not refreshed checkout promises.
- Logical symbol integration is complete with verified backup and changed-sheet
  visual review. Next close actual duty/suppression and footprint qualification.
  The earlier SMAJ18CA candidate does not establish Panasonic's >=24V coil
  suppression recommendation; do not freeze it or auto-substitute a higher clamp.
  K1 rectangular openings and connector mating-view numbering remain held.

Emergency release may restore actuator power, but STM drive and Orin arm motion
permission must remain disabled until fresh UI enable. Firmware is deferred.
Auxiliary status and ERC do not prove that power contacts opened.

## Sources and evidence

[Panasonic CP1a-12V specifications](https://industry.panasonic.eu/pd-379080/relays/relays/automotive-relays/cp-relays/cp1a-12v)
were rechecked2026-10-09. [Exact ACP331 drawing](https://mediap.industry.panasonic.eu/assets/imported/industrial.panasonic.com/ac/cdn/e/control/relay/vehicle/cad/2d_dxf/acp331.dxf)
and CB/CPH references are retained in the
[physical-map register](PCB_A_PHYSICAL_PIN_MAPS.md). No purchase or supplier contact.

Reproducible source/map/calculation check:
`_common_relays_20261010/audit_common_relays.py`, `audit.json`, `current.xml`,
`current-erc.json`. Results and focused independent review:
`../docs/agentic/work/pcb-a-common-relay-choice-20261010.md`.
