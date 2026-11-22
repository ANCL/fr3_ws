# FIC1 FR3 −20°: ROS 2 / Gazebo simulation

[English](fic1-fr3-20deg.md) | [简体中文](zh-cn/fic1-fr3-20deg.md)

This experiment ports the FIC1 baseline of the [MATLAB FR3 −20° scenario](../../hmfc/docs/fic1-fr3-20deg.md) into a torque-driven Gazebo plant. Coordinates are FR3 base axes: $p=[x_b,z_b]^T$, $n=[0,1]^T$, with positive reaction along base $+Z$. World and base axes coincide. FIC1 receives the true normal; −20° identifies the accompanying NAC1/IAC1 comparison scenario.

## Quick start

Build the existing workspace dependencies with [the build script](../scripts/build.sh), then run from the workspace root:

```bash
source scripts/simulation_env.sh
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results/fic1_fr3_20deg/reference
python3 scripts/fic1_run.py --output results/fic1_repeat
python3 scripts/fic1_compare.py --run results/fic1_repeat
```

The runner starts [fic1.launch.py](../src/fr3_hmfc/launch/fic1.launch.py), activates FIC1 and the joint-state broadcaster, records 36 s of simulated motion, and stops its processes. The tool moves 300 mm along the plane while applying a 10 N normal reaction. Select a fresh output directory for each experiment. The accepted run is stored in [results/fic1_fr3_20deg/gazebo](https://github.com/ANCL/fr3_ws/tree/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo).

### Open the Gazebo GUI

To open Gazebo and automatically finish after 36 s of simulated motion, run:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --gui --output results/fic1_gui
```

The runner closes the simulation when the experiment finishes. Press `Ctrl+C` in the launching terminal to stop early.

To keep Gazebo open after the 36 s trajectory, launch it directly:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1.launch.py gui:=true output_dir:="$PWD/results/fic1_gui_manual"
```

The controller holds the final reference after the trajectory; press `Ctrl+C` in the launching terminal to exit. The output paths above are examples: choose a new directory for each run. Stop an existing simulation before starting the direct-launch command, which uses the sourced terminal's ROS domain and Gazebo partition.

## Running the simulation

The installed stack is Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, franka_description 2.9.0, libfranka 0.20.5, ros2_control 4.50.0 and gz_ros2_control 1.2.20. Exact baseline source versions are in [sources.repos](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos). The experiment adds the local C++17 `fr3_hmfc` package and uses the installed scientific Python, Xacro, YAML and plotting libraries.

- `--gui` opens Gazebo while the same experiment runs; the default is headless.
- `--physics-step 0.00005` selects the half-step verification. The default is 0.0001 s.
- The runner selects a process-specific ROS domain in 100–179, localhost discovery and a process-specific Gazebo partition. These settings apply to its child processes. `fic1_environment.json` records them.
- A wall-time timeout detects stalled runs. Interrupting the runner stops the launch and its remaining child processes. The completion marker is `fic1_complete.txt`.

| Output | Meaning |
| --- | --- |
| `fic1_controller.csv` | Physics stamp, elapsed time, state, reference, acceleration/force commands, commanded and transmitted joint torques |
| `fic1_contact.csv` | Applied point-contact force and point kinematics; force extrema over every logging interval |
| `fic1_robot.urdf`, `fic1_model.urdf` | Generated two-DOF physical description and official seven-axis libfranka model |
| `fic1_world.sdf`, `fic1_controllers.yaml` | Exact world, physical step and controller configuration |
| `fic1_validation.json`, `fic1_launch.log` | Comparison metrics and execution log |

## Robot and environment

| Item | Implementation |
| --- | --- |
| Bodies | Official unloaded FR3 geometry, COMs and inertias; links 2–3 and 4–7 are combined by URDF fixed-joint reduction |
| Active joints | FR3 joints 2 and 4, standard effort commands and position/velocity/effort states |
| Exact locks | Joints 1/3/5/7 at zero and joint 6 at $\pi/2$, represented as fixed joints |
| Contact point | Unloaded flange origin, initially $[0.450,0,0.200]^T$ m to the displayed precision |
| Reference | $p_d:[0.550,0.200]^T\to[0.750,0.200]^T$ m, quintic move over 36 s; initial tangential error 100 mm |
| Gravity | World $[0,0,-9.81]^T$ m/s², included once in the controller torque |
| Actuation | Ideal torque actuation; active-axis effort limit 87 N·m and speed limit 2.62 rad/s |
| Joint/contact assumptions | Ideal joints, frictionless point contact, unloaded flange; visual meshes describe the scene |

The launch derives both URDFs from the installed official description. It removes joint friction/damping and robot collision elements only in the generated physical model, matching the MATLAB ideal-joint point-contact assumptions. Upstream repositories and the original official examples retain their existing sources. The plane is a visual surface; the project contact plugin supplies the actual point–plane force to Gazebo's DART physics engine.

## Contact mechanism

For penetration $\delta=0.200-p_z$ and normal speed $v_z$, the [contact system](../src/fr3_hmfc/src/fic1_contact.cpp) applies

$$
f=\begin{cases}\max(0,k\delta-dv_z),&\delta>0,\\0,&\delta\leq0,\end{cases}
\qquad k=10^6\ \mathrm{N/m},\quad d=10^3\ \mathrm{N\,s/m}.
$$

Initial preload is 9.98 N, obtained from 9.98 μm compression. The stiffness and damping match the MATLAB Spatial Contact case. This Kelvin–Voigt plant approximates the rigid constrained ODE through small normal compliance. The saved trajectory remains in positive contact.

The plugin computes flange position and velocity from the current physical joint states, then applies a world wrench at the flange through `Link::AddWorldWrench`. This uses each physics step's generalized state. During diagnosis, low-speed Gazebo link pose/velocity components remained unchanged for several milliseconds and generated force spikes with this stiff spring. The current point kinematics use exact locked-chain geometry and current joint state. The force in the CSV is the force actually applied to the plant; FIC1 with $k_f=0$ uses the fixed normal-force command.

## Interfaces and control

The control path is `FIC1 → ros2_control effort interfaces → Fic1Hardware → standard GazeboSimSystem → DART`. [Fic1Hardware](../src/fr3_hmfc/src/fic1_hardware.cpp) forwards the standard hardware interfaces and adds `fic1_clock/time`, stamped directly by the contact system's Gazebo `PreUpdate`. The pinned controller_manager and ResourceManager use asynchronously delivered ROS time in their callback arguments, so FIC1 uses this synchronous state for trajectory evaluation and logging. `/clock` remains available for ROS visualization.

| Interface | Type / direction |
| --- | --- |
| `fr3_joint2/effort`, `fr3_joint4/effort` | Controller → backend, total joint torque including gravity |
| Active joint `/position`, `/velocity`, `/effort` | Backend → controller, physical joint state and transmitted effort |
| `fic1_clock/time` | Backend → controller, exact physical-step time in seconds |
| `/joint_states`, `/tf`, `/tf_static` | Standard ROS joint and robot-state publishers; fixed axes come from URDF |
| `/clock` | Gazebo → ROS bridge, `rosgraph_msgs/msg/Clock` |
| `/controller_manager/*` | Standard controller load/configure/activate services |

The [controller model](../src/fr3_hmfc/include/fr3_hmfc/fic1_model.hpp) reconstructs the seven-axis state with exact locks and calls official `franka::Model` for $M,c,g,J$ and poses. It selects the 2/4 submatrix and base $X/Z$ Jacobian. With $K=J^{-1}$,

$$
\Lambda=K^TMK,\qquad \eta=K^T(c+g)-\Lambda\dot J\dot q,
$$
$$
u_p=\ddot p_d+22(\dot p_d-\dot p)+25(p_d-p),\qquad
F=\eta+\Lambda u_p-n\,10,\qquad\tau=J^TF.
$$

The implementation uses analytical $\dot J\dot q$, $k_p=25$, $k_v=22$, $k_f=0$ and $f_d=10$ N. It initializes torque during controller activation and checks finite state, Jacobian nonsingularity and the effort bound. The generic backend applies this total torque directly; this differs from the baseline Franka decorator, which adds gravity itself. The CSV separates total Cartesian force $F$, acceleration command $u_p$ and joint torque; the configuration records the fixed normal-force target. FIC2 converts its intrinsic reference into the same Cartesian reference and gives the same FIC1 commands with true geometry and identical gains; this port implements the FIC1 Cartesian form.

## Parameters, building and reference generation

| Source | Role / change procedure |
| --- | --- |
| [fic1_parameters.json](../src/fr3_hmfc/config/fic1_parameters.json) | MATLAB-exported initial state and experiment metadata; regenerate after changing the source scenario |
| [fic1_model.hpp](../src/fr3_hmfc/include/fr3_hmfc/fic1_model.hpp) | Fixed experiment's gains, reference and controller equations; rebuild after changes |
| [fic1_contact.cpp](../src/fr3_hmfc/src/fic1_contact.cpp) | Point geometry, normal force law and physical-step logging; rebuild after changes |
| [fic1.launch.py](../src/fr3_hmfc/launch/fic1.launch.py) | Official-model conversion, locks, world and controller configuration; restart after changes |
| [fic1_export_reference.m](../scripts/fic1_export_reference.m) | Independent MATLAB ODE integration and model-check export |
| [fic1_compare.py](../scripts/fic1_compare.py), [fic1_plot.py](../scripts/fic1_plot.py) | Acceptance metrics, figures and measured-state animation |

Rebuild the task package after initializing the baseline workspace:

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Regenerate the MATLAB reference without changing hmfc outputs:

```bash
matlab -batch "addpath('scripts'); fic1_export_reference('../hmfc','results/fic1_fr3_20deg/reference')"
ros2 run fr3_hmfc fic1_model_check results/fic1_fr3_20deg/reference/fic1_model.urdf \
  results/fic1_fr3_20deg/reference/fic1_model_checks.csv
python3 scripts/fic1_compare.py
python3 scripts/fic1_plot.py
python3 scripts/fic1_collect_evidence.py
```

The exported seven-axis model URDF is also saved by each launch. MATLAB R2026b Update 1 reintegrated the rigid ODE using `ode45`, relative tolerance $10^{-9}$, absolute tolerance $10^{-11}$ and maximum integration step 10 ms, sampled on a 2 ms output grid. Gazebo uses a 100 μs physics step, 1 ms controller updates and 1 ms controller/contact logging. Each contact log interval also preserves minimum/maximum force across all physical steps. The half-step run uses 50 μs physics with the same controller rate. Simulation time, ROS delivery time and wall time are recorded separately.

## Verification and results

The acceptance conditions were fixed before the experiments: maximum Cartesian position difference below 1 mm, maximum velocity difference below 5 mm/s and force difference below 0.5 N after 50 ms. Positive contact, joint position/velocity/effort limits and agreement between physical point kinematics and model kinematics are checked as well. Reference interpolation uses elapsed physical time, starting at controller activation.

The 181 independent MATLAB state checks passed for $J,M,g,c,\dot J\dot q$ and torque, with maximum absolute difference $4.62\times10^{-13}$. The full Gazebo run contains 36,001 controller samples over 36 s. Both the main run and half-step verification passed; complete-precision results are in [main validation](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json) and [half-step validation](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json).

| Metric | 100 μs physics | 50 μs physics |
| --- | ---: | ---: |
| Maximum position difference (mm) | 0.0574 | 0.0558 |
| Maximum velocity difference (mm/s) | 0.672 | 0.491 |
| Force difference after 50 ms (N) | 0.0593 | 0.0292 |
| Maximum torque-vector difference (N·m) | 0.0578 | 0.0299 |

The two Gazebo step sizes differ by at most 2.11 μm in position and 0.349 mm/s in velocity. Across all physics steps, the main run’s startup force peaks at 11.7 N and remains above 9.13 N; the half-step run peaks at 10.8 N and remains above 9.57 N. Both recorded zero lost-effort steps during active control. See [step comparison](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_step_comparison.json).

The observed maximum active-axis speed, acceleration and torque were 0.319 rad/s, 7.82 rad/s² and 43.1 N·m. The largest penetration was 11.6 μm. Final tangential tracking error was 0.00446 mm and final reaction was 10.0 N. The numerical difference combines compliant compression and sampled torque actuation. These results cover the unloaded locked-joint FR3 experiment; seven independently moving axes, payloads and hardware calibration are subsequent validation stages.

## Results and preview

![ODE comparison](figures/fic1_fr3_20deg/fic1_comparison.png)

![Measured-state scene at 18 s](figures/fic1_fr3_20deg/fic1_scene.png)

The scene and [GIF](figures/fic1_fr3_20deg/fic1_motion.gif) reconstruct the actual Gazebo joint trajectory and applied reaction, using the exact planar geometry. Playback covers the measured 36 s trajectory. [Media validation](figures/fic1_fr3_20deg/fic1_media_validation.json) records image size, decoded frame count and plot paths.

All curves use LaTeX text, 8 pt main fonts, 3.5 in single-column width and vector PDF exports; the overview is 7.16 in wide. This supplies editable figure sources for the IEEE TCST manuscript. Figures show active joints 2/4; the five locked axes are fixed by the physical model. FIC1 has a known normal and fixed gains.

| Quantity | Preview | Vector figure |
| --- | --- | --- |
| Position tracking | [PNG](figures/fic1_fr3_20deg/fic1_position.png) | [PDF](figures/fic1_fr3_20deg/fic1_position.pdf) |
| Velocity tracking | [PNG](figures/fic1_fr3_20deg/fic1_velocity.png) | [PDF](figures/fic1_fr3_20deg/fic1_velocity.pdf) |
| Contact force | [PNG](figures/fic1_fr3_20deg/fic1_contact_force.png) | [PDF](figures/fic1_fr3_20deg/fic1_contact_force.pdf) |
| Acceleration command | [PNG](figures/fic1_fr3_20deg/fic1_acceleration_command.png) | [PDF](figures/fic1_fr3_20deg/fic1_acceleration_command.pdf) |
| Cartesian force command | [PNG](figures/fic1_fr3_20deg/fic1_cartesian_force.png) | [PDF](figures/fic1_fr3_20deg/fic1_cartesian_force.pdf) |
| Joint torque | [PNG](figures/fic1_fr3_20deg/fic1_joint_torque.png) | [PDF](figures/fic1_fr3_20deg/fic1_joint_torque.pdf) |
| Joint velocity | [PNG](figures/fic1_fr3_20deg/fic1_joint_velocity.png) | [PDF](figures/fic1_fr3_20deg/fic1_joint_velocity.pdf) |
| Joint position | [PNG](figures/fic1_fr3_20deg/fic1_joint_position.png) | [PDF](figures/fic1_fr3_20deg/fic1_joint_position.pdf) |

The [provenance manifest](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_provenance.json) identifies the MATLAB source revision, official dependencies and data hashes. Diagnostic runs, including friction and cached-link variants, are preserved under `results/fic1_fr3_20deg/diagnostics/` with compressed raw CSV data. The [Chinese handoff](handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md) records implementation decisions and failed experiments.

Official interface references: [Jazzy gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html), [Gazebo 8 Link API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Link.html), [pinned libfranka model API](../src/libfranka/include/franka/model.h).
