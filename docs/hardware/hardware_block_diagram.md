# AMR Hardware Block Diagram

## Current Revision-A architecture (planned, 2026-10-08)

| Board | Current allocation |
| --- | --- |
| PCB-A | XT60 battery entry, master/fuses, drive/arm safety relays, regulators, four INA226 channels (system/arm/Orin/USB), hub power switch and panel status drivers |
| PCB-B | Nucleo/STM, MDD20A interfaces, two motor-current sensors and sensor I/O, telemetry and display data |
| PCB-C | Panel-supported main/mushroom, recessed STM Reset, Orin graceful power request, visible LEDs and replaceable display interface |

Details: [PCB-C plan](../../PCB/PCB_C_OPERATOR_PANEL_PLAN.md),
[control architecture](../../PCB/PCB_CONTROL_ARCHITECTURE.md),
[connector decisions](../../PCB/PCB_A_CONNECTOR_PLAN.md), and
[power budget](../../PCB/PCB_A_DEVICE_POWER_BUDGET.md).
PCB-A-to-PCB-B wiring uses J2 for drive power and planned combined J10
`PCB_B_POWER_CONTROL` for protected logic power/control/data. Separate J5 is
retired in the schematic; P4 logical allocation is drawn, physical part/contact
selection remains pending.
Display/UI connects once to PCB-A; data passes through to PCB-B. Whether safety
contacts share that same connector remains open. Safety contacts are hardwired,
not routed through display logic. Main commands a relay and carries control
current only. E-stop drops drive and arm, keeping logic/Orin/USB powered.
USB hub control is UI-only. STM normally stays powered with main; no STM power
button/latch/shutdown handshake. PCB-B/panel protection is autonomous, without
software switching. Orin graceful shutdown remains, but no automatic supply
cutoff. Exact Orin interface and UI fault reset need detailed qualification.
Defer duplicate digital rail-status circuits and separate USB PGOOD; retain
telemetry and hardware LEDs. See the
[simplification baseline](../../PCB/PCB_A_REV_A_SIMPLIFICATION_PLAN.md).
UI Drive/Arm Enable/Disable controls motion permission only, not actuator power;
Arm Disable stops and holds with torque. Emergency auxiliary status is conditioned
to STM; STM disables drive and reports the emergency to the Orin arm owner for
cancellation and latched motion disable. No automatic resume after startup/reset,
emergency recovery or fault clear. Automatic power return is approved and drawn;
controller/link-loss behaviour remains an open design gate. STM Reset is a
service restart, not fault reset or independent power switching. P4 reset and
floating DNP Orin contact pass-throughs are drawn; endpoint conditioning remains
unqualified. The auxiliary window/supervisor/opto draft needs PCB-B local2.2k
pull-down, B-local3.3V receiver bias on J10.39, remote PCB-C10k EOL and isolated
two-wire contact return. The five common-anode lamps need PCB-C470-ohm limiters;
J8.11 is protected5V, not return. Fault lamp is request-only, not a watchdog.
No new PCB-C schematic, firmware change or hardware validation yet.

## Legacy Nano-era diagram and notes (not Revision-A wiring)

The following drawing is retained only as historical reference. Its T-connector,
direct-load main/E-stop switch, shared Nano/USB rail and generic power-button
pin assumptions must not be copied into PCB-A/B/C. The current discharge
connector is XT60 and the main-control switch is not a guaranteed service
isolator. Verify the exact Orin carrier before assigning any power-button pins.

```mermaid
graph TD
  %% Battery and protections
  subgraph Battery_BMS
    BATT[12.8V LiFePO4 4S 18Ah + BMS<br/>T-connector]
    MSW[Main Power Switch]
    FUSE[Main Fuse]
    ESTOP[E-Stop]
    BATT --> MSW
    MSW --> FUSE
  end

  %% DC-DC supplies and rails
  subgraph Power_Supplies
    MPBUS[Motor Bus 12-14.6V]
    BUCK_JET[5V Buck/Boost Jetson + USB Extension ~6-8A]
    BUCK_LOGIC[5V Buck Logic/Enc/Prox ~2A LM2596]
    BUCK_12V[12V Buck Spare/Opt Sensors]
    ESTOP --> MPBUS
    MSW --> DVM[DSN-DVM/DUM-368 Volt Display]
    FUSE --> BSHUNT[External Battery Shunt<br/>50A min, 75/100A preferred]
    BSHUNT --> PWRDIST[Power Distribution]
    PWRDIST --> ESTOP
    PWRDIST --> BUCK_JET
    PWRDIST --> BUCK_LOGIC
    PWRDIST --> BUCK_12V
    BSHUNT --> INA226[INA226 Battery Monitor<br/>I2C voltage/current/power]
  end

  %% Drive system
  subgraph Drive
    MDD[Cytron MDD20A]
    CS_L[ACS758 Left 5V]
    CS_R[ACS758 Right 5V]
    M_L[Left Motor]
    M_R[Right Motor]
    MPBUS --> MDD
    MDD --> CS_L
    CS_L --> M_L
    MDD --> CS_R
    CS_R --> M_R
  end

  %% Control and compute
  subgraph Control
    STM[STM32 Nucleo F401RE]
    JET[Jetson Nano Dev Kit]
    USBHUB[Powered USB Extension / Hub]
    PWRBTN[Jetson Soft Power Button<br/>momentary to PWR_BTN]
  end

  %% Sensors
  subgraph Sensors
    ENC_L[Left Encoder 600 PPR<br/>5V NPN OC]
    ENC_R[Right Encoder 600 PPR<br/>5V NPN OC]
    LIDAR[YDLidar G4<br/>USB, 5V from hub]
    DEPTH[RealSense D455<br/>USB 3, 5V from hub]
    IMU[BNO080 or equivalent IMU dev board<br/>I2C, 3.3V]
    PROX[Proximity x4<br/>HC-SR04 ultrasonic 5V trig/echo]
  end

  %% Power distribution thick orange
  BUCK_JET --> JET
  BUCK_JET --> USBHUB
  USBHUB --> LIDAR
  USBHUB --> DEPTH
  BUCK_LOGIC --> STM
  BUCK_LOGIC --> ENC_L
  BUCK_LOGIC --> ENC_R
  BUCK_LOGIC --> PROX
  BUCK_LOGIC --> CS_L
  BUCK_LOGIC --> CS_R

  %% Control and signals thinner blue
  STM --> MDD
  ENC_L -.-> STM
  ENC_R -.-> STM
  CS_L -.-> STM
  CS_R -.-> STM
  INA226 -.-> STM
  ESTOP -.-> STM
  PROX -.-> STM
  LIDAR --> USBHUB
  DEPTH --> USBHUB
  USBHUB --> JET
  STM <-.-> JET
  IMU -.-> STM
  PWRBTN -.-> JET

  %% Styles: power vs data
  linkStyle 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22 stroke:#e67e22,stroke-width:3px;
  linkStyle 23,24,25,26,27,28,29,30,31,32,33,34,35 stroke:#1f78b4,stroke-width:1.5px;
```

- Encoders are powered from the 5 V logic rail and feed open-collector signals to the STM32 with pull-ups.
- Powered USB extension/hub arrows are correct: LiDAR and RealSense data go to the hub, hub data goes to Jetson, and the hub receives its own regulated 5 V input from the Jetson/USB buck/boost. This reduces USB peripheral power draw from the Jetson carrier and keeps the Jetson responsible primarily for data.
- The 5 V buck/boost feeding the Jetson/USB branch must be adjusted to 5.00 V before connection and sized for Jetson plus USB peripherals with derating and branch fusing.
- Power links are thick/orange; data/sense links are thinner/blue for quick visual separation.
- Main power switch sits at pack output ahead of fuse and E-Stop for full isolation during service/storage.
- Battery voltage display (DSN-DVM/DUM-368) taps the pack after the main switch so it is off when the robot is off; it is treated as display-only unless its exact module proves otherwise.
- Battery telemetry: planned INA226 I2C monitor on STM `PB8/PB9`, with an external shunt after the main fuse and before power distribution. Main battery current passes through the shunt, not through the INA226 PCB. STM firmware/CubeMX changes are still required.
- Battery auxiliary connector: unused 5/6-pin connector remains unassigned until pinout is verified.
- Proximity sensors: 4x HC-SR04 ultrasonic modules (5 V, trig/echo) wired to STM32 GPIO; echo lines must be level-shifted to 3.3 V and triggers staggered to avoid crosstalk.
- IMU: BNO080 or equivalent IMU dev board on planned STM I2C `PB8/PB9` (3.3 V), sharing the bus with INA226. Keep cable short, avoid vibration, and verify I2C addresses.
- Jetson soft power button: momentary N.O. switch across JET PWR_BTN to GND for graceful shutdown/start (no power cut).
