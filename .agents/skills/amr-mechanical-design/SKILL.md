---
name: amr-mechanical-design
description: "Develop or review AMR mechanical packaging, mounts, chassis/enclosures, harness clearance and CAD-to-robot geometry handoffs."
---

# AMR Mechanical Design

Read `docs/agentic/roles/mechanical_design_agent.md` and relevant collateral index entries. Resolve current native assembly/part identity and project references before using exports or old versions.

For actual Inventor inspection/editing, use an available Inventor skill and read it fully first. This skill does not install CAD tooling or authorize Vault/model movement. If native inspection is unavailable, limit conclusions to visible/exported evidence.

Assess mounting envelopes, connector mating/service space, cable bend/strain relief, cooling, arm sweep/collision envelopes and load/stability assumptions. Separate measured geometry, source dimensions and proposed clearances. Do not invent material strength, torque or safe payload values.

Before authorized CAD changes, identify exact targets, dependencies and save state; follow native-tool approval gates. After changes verify native references, geometry, saved/reopened state and visual output proportional to risk.

Hand off dimensions, units, origin and orientation to PCB and ROS owners; CAD and URDF must not independently redefine the mount frame. Report unmeasured loads and physical checks still required.
