# FR3 deployment progress

[中文](docs/zh-cn/PROGRESS.md)

- Status: complete, stages A–D accepted for the single-arm simulation baseline.
- Updated: 2026-11-19 (America/Edmonton).
- Entry points: [README](README.md), [interfaces](docs/INTERFACES.md), [plan](PLAN.md).

## Completed and verified
- A: Ubuntu 24.04.5 amd64, ROS Jazzy, Harmonic gz-sim 8.15.0, GCC 13.3.0, CMake 3.28.3 and tools/source audit. ROS CLI works. Reused existing stack; did not alter global configuration or other workspaces.
- B: official franka_ros2 jazzy 3.6.1 at 8c946641bdedaf20c35604d8bc5a809117e4ed6c; description 2.9.0, libfranka 0.20.5, ros2_control 4.50.0, gz_ros2_control 1.2.20, bundled realtime_tools 3.10.1. All exact commits in evidence/sources.repos. User installed required apt dependencies (127 additions / zero upgrades or removals in reviewed simulation); rosdep selected-closure check passed.
- B: `./scripts/build.sh` passed all 19 packages. Official example library requires MoveIt core/messages at build time; no planning runtime. Two-worker/two-job limits and package selection recorded in the script.
- C: corrected official visualization activates joint_state_broadcaster. Official impedance launch/controller unchanged; active with all seven effort commands claimed. Gazebo/RViz windows inspected and screenshots preserved. Finite continuous joint states, world/flange TF and bounded motion passed live assertions: 20 s wall / 17.3 s simulated, about 1.72e4 samples. See evidence/impedance.json.
- D: official model/state broadcasters activate; 52 model-output groups passed dimensions, finite values, SPD mass and valid rotation assertions. Minimum mass eigenvalue 1.13e-4. See evidence/model-validation.json.
- D: zero-command gravity hold passed for 8 s wall / 5.84 s simulated; no fall, negligible drift. Model pose agrees with TF. Synthetic state and advancing simulation time available through official semantic components/broadcaster.
- D: world +Z 30 N applied only to simulated link7; estimated base Z median −30.0 N. Frames O=fr3_link0, K=fr3_link8; O→K force/moment rotation verified. Unloaded residual force norm 0.0615 N; force cleared, post-clear residual <1 N. See evidence/wrench-validation.json.
- Runtime uses ROS domain 83, localhost discovery and GZ_PARTITION=fr3_ws_baseline; logs stay in workspace. All verification launches stopped.

## Failures, fixes and limits
- Normal sandbox DNS and sudo unavailable; scoped network execution fetched sources; host sudo required password, so user installed reviewed dependencies directly.
- Build attempt 1: missing test-assets prefix; restored official test auxiliary packages. Attempt 2: missing unrelated mobile/sensor/Desk prefixes; ignored those packages during discovery. Both failure logs retained; final 19-package build passed.
- Original visualization: pure description URDF omitted Gazebo control plugin; no controller-manager service. Minimal patch changes model entry point/fixed frame and removes fake duplicate joint publisher. Saved in patches/0001-visualization-gazebo-model.patch; syntax, URDF structure and live activation passed. No other upstream source modified; root workspace has no Git repository or new deployment commit.
- Initial timestamp assertion required strict uniqueness and failed; single-publisher diagnosis showed repeated clock stamps. Final probe verifies nondecreasing stamps, actual time advancement and bounded gaps, records duplicates. Impedance median interval 1 ms, max gap 19 ms, simulation/wall ratio 0.842. Physics step 1 ms and requested controller rate 1000 Hz are not hard real-time proof.
- Original GUI screenshot helper stalled after its window exited; stopped only that helper, then captured active Gazebo/RViz windows with bounded commands. No unrelated process cleanup.
- Upstream warning classes: skipped IMUs, deprecated APIs/plugin alias, component statistics unavailable, EGL fallback. Active runtime had no blocking ERROR; Gazebo shutdown required SIGTERM escalation, retained in logs. Do not label shutdown fully graceful.
- Franka tau_J is synthetic model g+c; Gazebo transmitted effort differs. Desired/commanded state and safety/communication flags contain defaults. Backend adds gravity; do not add it again in controller commands.
- Wrench sign is reaction convention in this pinned simulation; hardware equivalence is unproven. TCP scalar interfaces are simulation-specific. External estimate is not contact-force truth.
- Full upstream tests, long endurance, real robot, real-time/safety behavior, nonidentity tools and calibrated contact dynamics not tested. No HMFC controller developed.

## Files and evidence
- Root/bilingual README, PLAN, PROGRESS; docs/INTERFACES.md and docs/zh-cn/INTERFACES.md.
- dependencies.repos; scripts/build.sh, simulation_env.sh and read-only verification scripts.
- evidence/: build/audit/launch/controller logs, commits, raw JSON metrics, generated URDF and GUI PNGs. Raw evidence retains full precision intentionally; narrative measurements use at most three significant digits.
- patches/0001-visualization-gazebo-model.patch reproduces the only upstream change. AGENTS.md untouched.

## Next authorized work
No remaining deployment action. Await a separate HMFC task. First define force sign, reference frames, torque/state semantics and tool/load assumptions; verify these contracts before integrating a controller. Use `source scripts/simulation_env.sh` and the README commands to restart the baseline.
- Final process audit found one Gazebo child left after launch shutdown; verified its workspace partition and terminated that exact PID. Removed only generated untracked ros2controlcli bytecode. Upstream diff: one visualization launch file, four insertions / fourteen deletions; git diff --check passed.
- Final check: task Gazebo PID absent; isolated `ros2 node list --no-daemon --spin-time 1` returned no nodes (evidence/final-node-list.txt). Deployment complete and stopped.
