# STM firmware baseline

The current firmware source is `STM/STM_Firmware_AMR_v2`. It includes the application and vendor sources, CubeMX project metadata, debug launch definition and linker scripts. The active firmware files match the laptop handoff and the existing main branch byte for byte. This migration removes archived firmware projects and the duplicate submodule mapping from the current tree. Git history retains the previously tracked copies.

The baseline preserves the micro-ROS submodule pin at `231fb1cf15f45f8752f0399147707d2021236648`. The configured upstream and the available local Git objects did not provide that commit during the migration. A clean submodule checkout and firmware build remain unverified. The snapshot has the CubeMX IOC file and omits the CubeIDE `.project` and `.cproject` descriptors.

Compare the Jetson firmware and its micro-ROS revision against this baseline when Jetson is reachable. If Jetson has the newer working version, carry that version and its dependency provenance forward in a separate commit. Keep the existing D: and Drive firmware copies available for recovery until the dependency can be reproduced.
