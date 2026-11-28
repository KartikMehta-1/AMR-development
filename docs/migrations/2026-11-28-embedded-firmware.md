# Active embedded firmware migration

The current firmware source is STM/STM_Firmware_AMR_v2. Keep its Core, Drivers and Middlewares sources, CubeMX IOC and MX project metadata, debug launch definition and linker scripts. The micro_ros_stm32cubemx_utils dependency remains pinned at commit 231fb1cf15f45f8752f0399147707d2021236648; its configured upstream currently returns no such commit, and the active local dependency directory is empty. A normal recursive initialization is therefore not currently verified. The configured humble branch is not a request to update the pinned commit.

Archived STM_Firmware_, STM_MotorCheck and STM_SRM_CurrentBench copies and the root-level firmware duplicate are excluded from this current-source tree. Their previously tracked history remains available in the handoff commit. Generated build outputs are excluded. Shared firmware architecture and hardware interface documents remain under docs/architecture and docs/hardware.

Retained source blobs match the existing handoff commit. No motor-control, fault, current-sensing, e-stop or micro-ROS behavior was edited. Source-only repository checks apply; no firmware flashing or robot runtime was started. Native .project/.cproject CubeIDE descriptors were not present in this source snapshot, so this migration does not establish a turnkey IDE build; retain the IOC for the normal documented project-generation workflow.

## Dependency recovery hold

Do not remove the original firmware copies until the missing active dependency is recovered or otherwise explicitly resolved. Commit 231fb1cf15f45f8752f0399147707d2021236648 is absent from the configured public upstream and from this PC's available Git objects. The root-level duplicate has a different revision, bd531b273c1bcd070b3143c5642128ec75a6f04e, and must not be substituted silently. Kartik identified Jetson as a possible recovery source; this PC cannot resolve the jetson SSH alias and the visible Orin Tailscale peer was offline. No firmware or robot-runtime changes were made.
