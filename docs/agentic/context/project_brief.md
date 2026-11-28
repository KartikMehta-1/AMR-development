# AMR shared project briefing

Updated 2026-10-08. This is the common orientation for every engineering role. It records project direction and dated checkpoints, not current robot readiness. Load the role handoff and inspect the current task sources before relying on a checkpoint.

## Product and hardware direction

The project is a differential-drive AMR with one mounted SO-101 manipulator. The near-term product path is guarded indoor navigation and delivery; manipulation, perception and more capable autonomy remain separate development and acceptance workstreams. The roadmap and completed milestones belong in `docs/project/AMR_project.md`, not in sixteen independent copies.

Keep the first custom boards carrier-first: retain the Nucleo-F401RE, Cytron MDD20A and converter modules until measured requirements justify bare-component integration. Do not freeze battery/BMS, fuse, converter, connector, copper or thermal ratings from provisional allowances. Planned sensors and telemetry are not evidence of installed, calibrated hardware.

## Runtime and control boundaries

The recorded NUC plus Jetson Nano/Foxy configuration is the validated fallback. Orin NX/Humble is the target compute and active migration profile; recorded mounted bring-up is not completion of supervised floor acceptance. Older runbooks describing Foxy as the only current runtime must be interpreted against the task's selected profile and current Docker/launch files. No historical IP address, device path or running-process statement proves a live connection today.

Base commands follow mission/Nav2, `diff_drive_controller`, `amr_hardware`, micro-ROS, STM firmware and the motor driver. Active firmware is `STM/STM_Firmware_AMR_v2`; active ROS sources are under `ros_ws/src`. Arm execution uses the MoveIt/trajectory bridge and SO-101 servo interface. Agents, display UI, voice and perception must not create parallel raw actuator-control paths. Perception results are proposals, not execution authority.

The manipulator checkpoint records working serial/trajectory and camera-preview paths. Physical joint limits, calibration, collision constraints and supervised acceptance still need the domain sources and fresh checks. Do not extrapolate a bring-up test to general autonomous operation.

## PCB architecture and present checkpoint

- PCB-A: battery entry, main relay, branch distribution/fusing, independent drive/arm emergency power cuts, regulator/module integration, protection, rail/current monitoring and inter-board connectors.
- PCB-B: STM/controller carrier, motor-driver integration/interfaces and individual motor current sensing. Exact pin allocation and ratings remain design tasks.
- PCB-C: operator panel, display/UI connection and panel controls/indicators. Allocation follows the connector and panel plans; it is not a second power-distribution board.

The clean physical panel has main ON/OFF, emergency mushroom, recessed STM reset and momentary Orin graceful power control. Drive/arm Enable and Disable are UI functions, not physical start/stop switches. There is no separate STM power-off requirement or physical USB service switch.

Approved behavior is automatic actuator-power restoration when the emergency mushroom is released, with motion permissions remaining disabled until a fresh UI Enable. STM owns drive permission; Orin owns arm permission. UI Disable stops/rejects motion commands without requiring actuator power removal. Emergency power cutting remains hardwired and independent of software. Main ON can keep compute, STM, panel and USB powered during an emergency stop.

The 2026-10-08 PCB build-log checkpoint records root/drive/arm/connector migration, backup and netlist/visual checks, with the same 24 pre-existing ERC findings and no new findings. This is not ERC-clean, fabrication-ready or physically safety-qualified. Recheck the saved root and seven child schematics; PCB-B/C are still planned designs.

## Important unfinished interfaces

The new power-restoration/UI permission architecture is not yet implemented and validated in firmware and Orin software. Kartik deferred firmware updates until the boards are designed. Do not operate the revised architecture with unchanged software on the assumption that the new behavior already exists.

Emergency auxiliary-status/reset conditioning, controller-loss behavior, boot/reset GPIO defaults and STM-to-Orin permission acknowledgement/stale-state handling remain engineering work. J10.19 is a reserved emergency-status interface, not proof of a qualified circuit. Two NC emergency branches are not automatically a redundant, monitored safety system.

Power budgeting, component selection, connector/pin reconciliation, electrical cleanup, layout and thermal/current qualification remain gated by source evidence and measurements. Previous architecture approval does not authorize motion, resetting faults, enabling controllers, flashing or starting hardware runtime.

## Agent routing

Follow `docs/agentic/agent_delegation_policy.md`: handle simple tasks directly in the relevant role, delegate substantive domain work and add focused independent review for consequential safety/interface work. Use the smallest useful team; preserve the requested mode and scope. No automatic hardware action or recursive worker delegation is authorized.

## Canonical context

Shared source paths are listed in `docs/agentic/engineering_team.yaml`; role-specific source paths are in `context/roles/` and the collateral index. The PCB control architecture states approved intent; the build log records dated work; native schematics and current code show implementation. Conflicts must be reported and reconciled, not hidden by rewriting a memory file.

This briefing does not supersede `AGENTS.md`, permissions or role contracts. The source snapshot can detect changes to listed files only; unchanged bytes do not establish correctness or readiness.
