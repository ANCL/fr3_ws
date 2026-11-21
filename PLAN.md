# FR3 deployment plan

[中文](docs/zh-cn/PLAN.md)

## Goal and scope
Deploy and verify one ungripped FR3 using Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic and official franka_ros2 jazzy sources. No HMFC controller, real robot access, driver/kernel/network changes, or unrelated workspace edits. Preserve AGENTS.md.

## Stages and acceptance
1. [x] A: audit installed tools, sources, permissions, disk and existing workspaces; confirm native compatibility and working ROS CLI.
2. [x] B: obtain official sources and pinned dependencies; install only required dependencies after reviewing package changes; build required packages and verify discovery.
3. [x] C: run official visualization and joint impedance examples; verify controller activation, finite continuous joint states, stable motion and transforms. Mark GUI separately if unavailable.
4. [x] D: verify torque/state/model interfaces and document units, frames, gravity conventions, timing and simulation/hardware differences; do not implement HMFC.

## Execution choices
Prefer installed compatible packages and upstream launch files. Record source commits and command evidence. Use a workspace-local dependency prefix if appropriate; report native conflicts before considering official Docker. Major system changes and real hardware access require user approval. Simulation-only read-only probes may be added independently of upstream code.
