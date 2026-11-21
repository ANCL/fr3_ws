# Franka FR3 simulation baseline

[中文](docs/zh-cn/README.md)

Stages A–D completed on 2026-11-19 (America/Edmonton): one FR3, no gripper, official joint impedance example, Gazebo/RViz GUI, headless gravity hold and model/state interface verification. This is a simulation baseline; real-time hardware behavior is not certified. See [interfaces](docs/INTERFACES.md), [plan](PLAN.md) and [progress](PROGRESS.md).

## Run

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch franka_gazebo_bringup visualize_franka_robot.launch.py
# Stop the first launch before running another simulation in this partition.
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller
```

For a headless run, append `rviz:=false 'gz_args:=-r -s empty.sdf'` to the controller launch. The environment script selects ROS domain 83, localhost discovery, a workspace-specific Gazebo partition and local logs. It changes only the terminal environment. Verification launches have been stopped.

## Versions and installation

| Component | Verified version |
|---|---|
| Ubuntu / architecture | 24.04.5 LTS / x86_64 |
| ROS / Gazebo | Jazzy / Harmonic, gz-sim 8.15.0 |
| franka_ros2 | 3.6.1, local/fr3-simulation, `9b2f3c767d5efe6aee3f86138f0d08262a9ba994` |
| franka_description | 2.9.0 |
| libfranka | 0.20.5 |
| ros2_control / gz_ros2_control | 4.50.0 / 1.2.20, official jazzy branches |
| realtime_tools | 3.10.1, bundled with franka_ros2 |
| Pinocchio / ros_gz | 4.1.0 / 1.0.25 |
| GCC / CMake | 13.3.0 / 3.28.3 |

Exact dependency commits are in [sources.repos](evidence/sources.repos); binary package versions are in [key-packages.txt](evidence/key-packages.txt). Version identifiers and source IDs retain exact precision.

Compatible ROS/Gazebo and build tools were reused. The user installed the reviewed apt list: 127 added packages, zero upgrades/removals in the preflight plan. Four required source dependencies were imported from the official manifest. Optional gripper/camera/mobile dependency repositories were excluded. The official example library requires MoveIt core/messages for compilation; no motion-planning service is launched.

```bash
sudo apt-get install --no-install-recommends $(cat evidence/required-apt-packages.txt)
./scripts/build.sh
```

The build selects 19 required/support packages, ignores unused mobile/sensor/Desk packages, and limits concurrent work to two workers and two compiler jobs per worker. Official ros2_control and bundled realtime_tools overlay installed ROS packages; this exact combination was runtime-tested. All upstream repositories remain unmodified except the visualization patch below. The workspace root is a Git repository; build products, temporary files and local agent configuration are excluded by `.gitignore`.

The five upstream repositories are Git submodules at `src/franka_ros2`, `src/franka_description`, `src/libfranka`, `src/gz_ros2_control` and `src/ros2_control`, pinned to the revisions in [sources.repos](evidence/sources.repos). The `libfranka/common` dependency is an existing nested submodule. After a fresh clone, initialize the sources:

```bash
git submodule update --init --recursive
```

The visualization patch is committed on the local `franka_ros2` branch `local/fr3-simulation`, based on upstream commit `8c946641bdedaf20c35604d8bc5a809117e4ed6c`. For checkout on another machine, publish this commit to an accessible fork and update the submodule URL before initialization. After moving franka_ros2 from `src/` to `src/franka_ros2/`, a clean rebuild on 2026-11-21 completed all 19 selected packages in 204 s. The rebuilt package prefixes, three shared libraries, seven-joint effort-command URDF, source paths and both launch argument lists passed the [installation checks](evidence/rebuild-validation.txt). Launch argument outputs are saved for [visualization](evidence/rebuild-visualization-launch-args.txt) and [joint impedance](evidence/rebuild-controller-launch-args.txt). The simulation measurements below come from the 2026-11-19 baseline.

## Necessary patch

The original visualization launch used the pure description URDF, so it spawned a model without a Gazebo control plugin and waited indefinitely for controller-manager services. [Saved patch](patches/0001-visualization-gazebo-model.patch) switches to the official simulation URDF, sets RViz fixed frame to `world`, and removes a redundant joint_state_publisher that would duplicate simulated joint states. Syntax, generated URDF structure and runtime controller activation were checked. The official impedance launch/controller code is unchanged.

## Validation

| Check | Actual result / evidence |
|---|---|
| Environment / dependency audit | ROS CLI works; official Noble sources; selected closure `rosdep check` passed |
| Compilation | Clean rebuild on 2026-11-21: 19 packages passed in 204 s; [build log](evidence/build.txt). Two earlier selection failures retained in `evidence/build-attempt-*.txt` |
| Corrected visualization | Model spawned, joint_state_broadcaster active; original/fixed logs preserved |
| Official joint impedance | Active controller and seven claimed effort commands; 20 s wall / 17.3 s simulated; $1.72\times10^4$ finite states; joint 4/5 spans 0.811/0.746 rad; max speed 0.544 rad/s; [assertion report](evidence/impedance.json) |
| GUI and TF | Gazebo FR3 visible; RViz Global/RobotModel Status OK; world-to-flange TF valid; [Gazebo](evidence/impedance-gazebo.png), [RViz](evidence/impedance-rviz.png) |
| Gravity hold | Official zero-command controller, gravity enabled; 8 s wall / 5.84 s simulated, negligible drift; [report](evidence/gravity-hold.json) |
| Dynamics | Official semantic model controller: 52 sets of finite $M$, $c$, $g$, pose and Jacobians; $M$ symmetric positive definite, minimum eigenvalue $1.13\times10^{-4}$; [report](evidence/model-validation.json) |
| Franka state and frames | Official broadcaster active; finite states, advancing simulation time, unloaded model pose agrees with TF |
| External wrench | Applied world +Z 30 N; median base estimate Z = −30.0 N; unloaded force norm 0.0615 N; O→K force/moment rotations checked, force cleared; [report](evidence/wrench-validation.json) |

Re-run the read-only probe in a second sourced terminal while the impedance example runs:

```bash
python3 scripts/verify_joint_states.py --duration 20 --mode impedance --output evidence/impedance.json
```

`sample_robot_state.py` requires the official state broadcaster. `verify_model.py` checks official model-controller logs; `verify_wrench.py` checks the saved known-force experiment. Assertions were executed against live/saved evidence. Full upstream unit/regression suites and optional robot configurations were not run.

## Limits and next stage

- The physics step is 1 ms and controller configuration is 1000 Hz in simulation time. Joint-state stamps can repeat; the impedance sample's median interval was 1 ms and maximum gap 19 ms, with observed simulation/wall ratio about 0.842. This does not establish hard real-time timing or sustained 1 kHz topic delivery.
- Backend adds gravity; controller commands must exclude it. Synthetic Franka `tau_J` is model $g+c$, different from Gazebo transmitted effort; desired state fields and communication/safety flags include simulation defaults.
- This backend reports external force with reaction sign (opposite the applied push). Its TCP scalar interfaces are simulation-specific. Do not assume identical wrench semantics on hardware or equate residual estimates with contact-force truth.
- Noncritical startup warnings include skipped IMUs, deprecated APIs/plugin alias and unavailable component statistics; GUI also reported EGL fallback warnings. No active-run ERROR blocked acceptance. Shutdown needed launch's SIGTERM escalation for Gazebo; associated exit ERROR entries remain in logs, and the test processes were stopped.
- Real hardware, safety/real-time limits, long-duration endurance, nonidentity tools and calibrated contact models remain unverified.

Deployment stops here. The next separately authorized task should define HMFC frames, external-force sign and torque/state requirements against [the interface report](docs/INTERFACES.md); acceptance should establish those conventions before a controller is connected.

Official references: [Franka jazzy installation](https://github.com/frankarobotics/franka_ros2/tree/jazzy), [Gazebo/ROS compatibility](https://gazebosim.org/docs/harmonic/ros_installation/), [libfranka torque command contract](https://github.com/frankarobotics/libfranka/blob/0.20.5/include/franka/control_types.h).
