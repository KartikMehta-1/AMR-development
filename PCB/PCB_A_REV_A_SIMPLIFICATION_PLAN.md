# PCB-A Revision-A simplification baseline

## 2026-10-08 control architecture override

The [clean-panel control architecture](PCB_CONTROL_ARCHITECTURE.md) and
[connector draft P3](PCB_A_CONNECTOR_PLAN.md) supersede the physical
Drive/Arm Enable/Disable and no-STM-button assumptions below. Keep main,
emergency mushroom, recessed STM Reset and Orin graceful shutdown/wake.
UI Enable/Disable gates motion only, leaving actuator supply available; Arm
Disable stops and holds rather than freeing servos. No independent STM power
switch is added. Hardware emergency interruption remains independent of all
controllers, with separate conditioned status to STM and propagation to Orin.
Automatic power return after emergency release is approved, with motion
permissions OFF until fresh UI Enable. PCB-A K4/K6 start/self-hold paths are
removed and J9.5/.8 are no-connect. Controller-loss behaviour and reset/status
conditioning remain design gates. The remaining
2026-09-25 text is the previous baseline except where unaffected (supplies,
protection, monitoring and carrier-first integration). Firmware remains unchanged
and is deferred until board design; see the build log for source-check results.

Date: 2026-09-25. Approved planning direction; schematic edits and electrical
qualification are still pending. This baseline supersedes earlier STM power-off
proposals and unnecessary status reservations. It does not change live firmware.

## Decisions

- STM/PCB-B remains powered whenever the main-switched logic supply is healthy.
  Remove the separate STM power button, power latch, shutdown request/acknowledgement
  and intentional independent STM supply switching. Protection may still interrupt
  power on a fault. No STM NRST/RESET pin is used as a robot-disable input.
- PCB-B and panel each retain autonomous output protection, normally on with
  main power. No software enable or dedicated power-good circuit is required for
  these branches. Fuse versus current-limited switch remains a selection task;
  coordination with the regulator, cable and connector must be demonstrated.
  A converter in current limit may not blow a fuse promptly: do not assume a
  fuse alone guarantees that a panel short leaves STM running.
- USB hub retains the agreed guarded UI/STM-controlled protected switch. Prefer
  integrated fault feedback; separate USB power-good detection is optional and
  deferred unless a diagnostic requirement justifies it. Enable is not proof
  of output power or USB readiness. Reset/default/backfeed behavior remains open.
- Retain Orin graceful shutdown and a qualified carrier power-button/wake path.
  Leave its converter energized until main OFF. Do not add automatic Orin supply
  cutoff or elaborate discrete shutdown-handshake logic for Rev A. The exact
  interface and completion indication remain TBD; heartbeat loss is not proof
  of shutdown. No arbitrary carrier pin or fixed delay is a shutdown guarantee.
- Defer separate digital MAIN_ON_STATUS, DRIVE_ENABLED_STATUS and
  ARM_ENABLED_STATUS circuitry when it merely duplicates existing telemetry.
  Display rail presence may use SYS_BUS_SENSE_DIV / pack INA226, DRIVE_BUS_SENSE_DIV,
  and post-relay arm INA226, respectively. Missing/stale readings mean unknown.
  This is not a replacement for a required safety interlock/contact monitor.
  Retain independent hardware main/drive/arm/E-stop LEDs and fault indication.
- Retain both INA226s, existing voltage dividers, monitoring 3.3 V rail and test
  points. Two individual motor-current sensors remain on PCB-B. Do not add the
  deferred pre-relay arm divider. Address jumpers may remain for Rev A.
- Keep J7 auxiliary output/protection DNP; audio is intended through the hub.
  Keep K2/RPRE1 precharge DNP pending inrush/contact-rating evidence, not because
  precharge has been proved unnecessary. Do not freeze ratings from this review.
- Keep all three PCB roles, seven child sheets, main/master switching, branch
  fuses, separate actuator relays and physical Enable/Disable/E-stop controls.
- A qualified PCB-mounted logic buck module is an OPTION, not an approved
  replacement for U3/L4/D10/C12-C15. Retain the existing LM2596 circuit for now.
  No loose-wired replacement or new bare-MCU design is introduced.

## Required safety closure (not optional complexity)

The saved drive/arm inhibit MOSFETs Q3/Q5 have gate pull-downs. Loss of STM
power or its cable does not assert active-high inhibit; a relay self-hold can
persist. Define and validate reset/brownout/disconnect behavior. A simple
self-hold does not establish fresh-enable behavior with a held/stuck button.

Current firmware main.c initializes enable_cmd=true, and control_state.c can
clear a fault then enable from the same asserted command. This is source evidence,
not a claim of immediate motion or a live test. The existing /amr_stm/enable
software path gates base control, not physical power or the SO-101 arm. Complete
startup/fault-clear/fresh-enable integration before claiming safe restart.
STM_ALIVE remains a reservation for this review; a named heartbeat is not itself
a watchdog/interlock. Do not bypass hardwired stopping or remove fault checks.

## Connector cleanup: draft P2, no renumbering

The connector plan contains the full mapping. Preserve existing connector sizes
and return pins until physical selection; no new GPIO assignment is made.

| Position | Revised intent | Manual schematic action |
| --- | --- | --- |
| J8.12 / J8.13 | Spare; STM button removed | Remove obsolete request wire/label and button-reference note; use detached spare text |
| J10.31 / J10.32 | Spare; STM shutdown request/ack removed | Replace the two detached text reservations with spare notes; leave unwired |
| J10.33 | STM_ALIVE, safety review TBD | Keep detached text only; do not remove with shutdown pins |
| J10.20 / .21 / .22 | Reserved; duplicate digital rail status deferred | Remove connector-only stubs/labels after checking no functional consumers; use detached text |
| J10.29 | Optional USB_HUB_PGOOD, deferred | Detached text; remove unsupported electrical interface through Sheet 07/root |
| J10.34 / .35 | Optional Orin interface, unresolved | Keep text only; no automatic-cutoff handshake circuit |
| J10.36 / .37 | Optional Orin supply diagnostics | Preserve reservation; do not invent circuits before carrier/converter selection |

Spare/TBD text is not a net label. Do not join spare pins under a common SPARE
net or mark unresolved functions permanently no-connect merely to silence ERC.

## KiCad work order

1. Save All; the last inspected committed-to-disk schematic save was 01:37 on
   2026-09-25, with a later root autosave. No editor content is overwritten here.
2. First small edit: retire J8.12/.13 and J10.31/.32 STM shutdown reservations.
   Keep J10.33 and existing monitoring/inhibit/data/power pins unchanged. Review.
3. Defer the duplicate status and optional USB_PGOOD interfaces as listed above;
   synchronize changed Sheet 07 hierarchical labels and root sheet pins. Review.
4. Sheet 06: retain U3/U4, MOD1-MOD3, dividers and test points. Design an
   autonomous PCB-B protected feed, then panel protection, then the hub switch.
   PCB-B allowance is 0.67 A at 5 V, NOT measured demand. A roughly 1 A threshold
   was a candidate, not a selected fuse/current-limit rating. TPS2553DBVR-1/U5
   was discussed but is not selected or present in the inspected schematic;
   pause custom-symbol placement until protection architecture is finalized.
5. Keep LOGIC_5V -> protection -> PCB_B_5V_PROT -> J10.1 and
   LOGIC_5V -> separate protection -> PANEL_5V_PROT -> J8.1.
   Do not alias the raw rails to protected outputs. Protection selection must
   address shorts, inrush, voltage drop, thermal limits and credible overvoltage;
   current limiting alone does not protect against every regulator failure.
6. Complete real relay/suppression selection and the safety closure above;
   finish panel drivers and qualified Orin interface, then full root ERC,
   footprint/connector review and layout. No layout/fabrication readiness yet.

## Normal shutdown intent

Stop work; support the arm/load as needed; disable drive and arm through the
guarded/hardwired paths; shut down Orin and verify completion; then main OFF.
STM needs no separate power-off step and remains available for monitoring.
Main OFF remains an immediate cutoff, not a graceful-shutdown sequencer.

Documentation/source-only update: no schematic, PCB, firmware, runtime or hardware
changes. See the build log for validation and the next manual checkpoint.
