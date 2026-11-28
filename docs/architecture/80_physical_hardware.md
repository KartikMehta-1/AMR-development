# Physical Hardware Architecture

Owner: STM Firmware Agent  
Secondary: Runtime Environment Agent  
Status: Active

This is the architecture-facing summary for physical hardware. Detailed wiring and component specifics remain under `docs/hardware`.

## Responsibility

- Power distribution, motor driver, STM32, Jetson, sensors, and physical safety interfaces.
- Relationship between compute, firmware, drive hardware, sensors, and wiring.
- Hardware constraints that affect runtime, firmware, or ROS behavior.

## Revision-A PCB architecture (planned, 2026-10-08)

- PCB-A: power distribution, hardware safety, system/arm/Orin/USB monitoring, converter
  stages, protected hub switching and panel LED drivers.
- PCB-B: STM/motor interfaces, two individual motor-current sensors, robot I/O
  and display/telemetry ownership.
- PCB-C: operator-panel controls, visible LEDs and replaceable display interface;
  prefer PCB-terminal main/mushroom controls supported by the enclosure.
- Physical target: main, mushroom, recessed STM Reset and Orin graceful
  shutdown/wake. Drive/Arm Enable/Disable is UI motion permission, not supply
  switching; arm stop retains holding torque. USB power and guarded fault clear
  are UI-only. STM stays normally powered; no independent power switch/latch.
  Reset and Orin interfaces need qualification; no manual power-rearm button is planned.
- Emergency contacts interrupt actuator power independently; a separate
  conditioned status reaches STM, which disables drive and informs Orin to
  cancel/latch arm execution disabled. Boot/reset/fault clear/emergency release
  must not restore old motion permissions. Emergency release restores actuator
  power automatically if inhibits are LOW; user confirms no SO-101 power-up motion.
  PCB-A K4/K6 self-hold/start interfaces are removed; commissioning checks remain.
- PCB-A Sheet07 now draws provisional auxiliary window/supervisor/opto status
  and panel lamp sinks. P4 allocates J10.39 to PCB-B-local3.3V receiver bias,
  separate from A LOGIC_3V3. PCB-B local2.2k receiver pull-down and PCB-C remote
  10k EOL/dedicated contact pair remain unbuilt requirements. J8.11 supplies
  common-anode lamps with individual PCB-C470-ohm limiters. Fault lamp is
  request-only; brownout/off-current and physical contact/harness qualification
  remain open. Source completion is not safety or fabrication approval.
- One display/UI connection to PCB-A with data passed through to PCB-B; whole-
  panel combined safety/UI connector remains open. Hardware E-stop bypasses all
  display electronics and drops both actuators while compute/logic/USB stay on.
- No PCB-C schematic or hardware qualification yet. The design keeps Nucleo
  and Cytron modules; it does not replace the active runtime or firmware.
- PCB-A to PCB-B: J2 remains drive power; J10 `PCB_B_POWER_CONTROL` combines
  former J5 logic power/load return with control/data. Dedicated rated power
  contacts and signal references are required; combined pinout remains TBD.

See [PCB-C plan](../../PCB/PCB_C_OPERATOR_PANEL_PLAN.md),
[control architecture](../../PCB/PCB_CONTROL_ARCHITECTURE.md),
[connector plan](../../PCB/PCB_A_CONNECTOR_PLAN.md) and
[budget](../../PCB/PCB_A_DEVICE_POWER_BUDGET.md). Orin, USB and logic supplies
are separate; current targets and all ratings remain provisional.

The [simplification baseline](../../PCB/PCB_A_REV_A_SIMPLIFICATION_PLAN.md)
retains autonomous PCB-B/panel protection, with no software switching or separate
power-good required. Duplicate digital rail-status circuitry and separate USB
PGOOD are deferred; existing telemetry and independent hardware LEDs remain.
Reset/brownout/controller-loss, stale UI Enable and fault-clear restart behavior are
still design gates. This documentation does not change active firmware.

## Legacy base-only physical block diagram

This older diagram omits the arm and the new panel/safety partition. It is
background context, not a Revision-A wiring instruction.

```mermaid
flowchart TB
  BAT[Battery / BMS / Fuse / Switch]
  ESTOP[E-stop]
  POWER[5 V / 12 V power rails]
  JETSON[Jetson runtime computer]
  USBEXT[Powered USB extension / hub]
  STM[STM32 controller]
  DRIVER[Cytron MDD20A]
  MOTORS[Drive motors]
  SENSORS[LiDAR / RealSense / IMU / encoders / current sensors]

  BAT --> ESTOP
  BAT --> POWER
  POWER --> JETSON
  POWER --> USBEXT
  POWER --> STM
  POWER --> SENSORS
  ESTOP --> DRIVER
  STM --> DRIVER
  DRIVER --> MOTORS
  MOTORS --> SENSORS
  SENSORS --> STM
  SENSORS --> USBEXT
  USBEXT --> JETSON
  STM <--> JETSON
```

The powered USB extension/hub has its own regulated 5 V input from the Jetson/USB
buck/boost branch. High-draw USB peripherals such as LiDAR and RealSense should
draw peripheral power from that branch instead of from the Jetson USB port; the
Jetson should primarily carry the USB data connection.

## Detailed Sources

- `docs/hardware/hardware_block_diagram.md`
- `docs/hardware/wiring_schematic.md`
- `docs/hardware/pin_map.yaml`
- `docs/hardware/Component_specifications.md`

## Current Detailed Diagrams Owned Here

- Hardware block diagram.
- Wiring schematic diagrams.

## Validation

- Documentation review and pin-map consistency checks.
- Hardware acceptance only when physically present and supervised.
