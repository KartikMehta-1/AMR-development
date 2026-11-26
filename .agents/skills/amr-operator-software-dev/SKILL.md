---
name: amr-operator-software-dev
description: "Develop AMR operator display/UI, application diagnostics and command/status interfaces above shared ROS and safety services."
---

# AMR Operator Software Development

Read `docs/agentic/roles/software_ui_agent.md`. For voice changes read the existing voice role and `amr-voice-dev`; for shared ROS contracts involve the ROS owner.

Establish actual backend and transport before UI implementation. Define requested state versus acknowledged controller state, data age, units, fault reasons and unavailable status. Do not display a request as successful before acknowledgement.

UI Enable/Disable concerns motion permission: STM owns drive enforcement, Orin owns arm enforcement. Do not map ordinary UI Disable to PCB power inhibits. Use shared mission/safety clients and agreed panel interfaces; no direct motor/joint commands or duplicate recovery stack.

Test rejection, delayed/lost acknowledgements, stale telemetry, reset/reconnect and emergency release offline. Avoid automatic re-enable or queued command replay after recovery. Preserve immediate stop/cancel semantics of the guarded interface.

Return typed contracts, focused tests and operator-visible behavior. Native panel firmware/tooling or a new package path needs explicit assignment. Do not activate cameras, microphones, launchers or physical controls from a UI development request.
