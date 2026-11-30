---
name: amr-nav-debug
description: "Use when diagnosing AMR navigation, localization, SLAM, AMCL, Nav2, TF, odometry, scan, map, named-place, or mission navigation failures. Prioritizes read-only inspection and does not start missions or motion without explicit supervised confirmation."
---

# AMR Navigation Debug

Use this skill when the user asks why navigation, localization, mapping, or named-place movement is failing.

## Source Of Truth

Read first:

- `docs/agentic/roles/navigation_mission_safety_agent.md`
- `docs/architecture/ros_stack_diagrams.md`
- `docs/agentic/amr_bringup_runbooks.md`

Read when relevant:

- `docs/agentic/agent_tool_permissions.md`
- `ros_ws/src/amr_description/config/nav2_params_amr.yaml`
- `ros_ws/src/amr_description/launch/`
- `ros_ws/src/amr_missions/config/places.yaml`

## Workflow

1. Identify whether this is source-only, runtime read-only, simulation, or supervised hardware.
2. For source-only work, inspect launch/config/package changes and mission place definitions.
3. For runtime diagnosis, apply the Class 2 live-inspection gate in `docs/agentic/agent_tool_permissions.md` before querying the robot.
4. Check the navigation chain in order:
   - `/scan`
   - `/amr_stm/wheel_state`
   - `/diff_drive_controller/odom`
   - `odom -> base_footprint`
   - `map -> odom`
   - lifecycle state for Nav2 nodes
   - mission server state
5. Do not start Nav2 goals, named-place missions, teleop, or recovery motion without explicit supervised confirmation.
6. If wheel state, STM comms, or fault masks are implicated, coordinate with STM Firmware and ROS Core / Hardware Interface contracts.

## Navigation Bringup Boundary

When the user explicitly asks for supervised navigation bringup, this skill may help start or inspect the dev-PC navigation layer after hardware is ready:

- Dev-PC Foxy container `amr_devpc`.
- `amr_scan_sanitizer.py`, `bringup_nav2.launch.py`, RViz, AMCL, and Nav2 lifecycle nodes.

Map readiness must be verified with a late subscriber, not just map-server logs:

```bash
python3 /workspaces/AMR-development/scripts/amr_wait_for_map.py --timeout 12
```

Current known maps:

- `my_new_map.yaml`: `259 x 160`, resolution `0.05`, origin `[-3.72, -1.4, 0]`.
- `my_hall_save.yaml`: `216 x 299`, resolution `0.05`, origin `[-7.16, -7.53, 0]`.

If `map_server` reports a load but late subscribers cannot receive `/map`, use the guarded static map publisher as a display/localization fallback only:

```bash
python3 /workspaces/AMR-development/scripts/amr_static_map_publisher.py <map.yaml>
```

Before enabling missions, verify fresh `/amcl_pose`, `map -> odom`, and active Nav2 lifecycle nodes. Do not send Nav2 goals from this skill unless the user explicitly approves a supervised motion test.

## Safe Commands

Read-only examples for a supervised live inspection confirmed in the current interaction:

```bash
ros2 topic list
ros2 node list
ros2 lifecycle get /controller_server
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
```

Prefer source inspection when runtime is not active.

## Output Format

```text
Navigation Chain
- Scan:
- Wheel state:
- Odom:
- TF:
- Localization:
- Nav2:
- Mission:

Likely Root Cause
- ...

Checks Run
- ...

Hardware/Motion Not Run
- ...

Next Safe Step
- ...
```
