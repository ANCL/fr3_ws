# FIC1: seven-axis Gazebo and offline FR3 hardware adaptation

[English](fic1-offline-hardware.md) | [简体中文](zh-cn/fic1-offline-hardware.md)

This experiment extends [FIC1](../../hmfc/docs/TCST26-1104.md#fic-1-task-space-tracking) to seven active FR3 joints. The same `fr3_hmfc/Fic1SevenController` plugin uses the Franka model/state ABI in Gazebo and in the generated real-backend configuration. Coordinates are base $X/Z$, $n=[0,1]^T$; the environment's reaction on the flange is positive along base $+Z$. The existing [ideal-lock experiment](fic1-fr3-20deg.md) remains available.

## Quick start

After [building](../scripts/build.sh), open Gazebo and keep the window open after the trajectory:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1_seven.launch.py gui:=true output_dir:="$PWD/results/fic1_preload_gui_manual"
```

Stop with `Ctrl+C`; stop any previous direct launch before starting another. Use a fresh output directory. For a headless run that records data and closes automatically, run from the workspace root:

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat
python3 scripts/fic1_seven_compare.py --run results/fic1_preload_repeat
```

Add `--gui` for Gazebo's graphical interface. The runner activates all seven effort interfaces, records 36 s of simulation and stops its child processes. Every run requires a fresh output directory. The tool moves from base $x=0.450$ m toward $0.750$ m with a 10 N final reaction target.

## Running and offline hardware configuration

The verified stack is ROS 2 Jazzy, Gazebo Harmonic, franka_ros2 3.6.1, franka_description 2.9.0, libfranka 0.20.5 and ros2_control 4.50.0. Exact revisions are recorded in [offline_contract.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json).

```bash
# Half-step verification, with the same controller and reference.
python3 scripts/fic1_run.py --seven-axis --physics-step 0.00005 --output results/fic1_preload_half_repeat
# No-contact check: motion plus five-coordinate posture hold, with zero force target.
python3 scripts/fic1_run.py --seven-axis --no-contact --output results/fic1_preload_free_repeat
# Generate real-backend files offline; this starts no hardware node.
ros2 launch fr3_hmfc fic1_seven.launch.py backend:=hardware output_dir:="$PWD/results/fic1_hardware_config"
```

The [launch](../src/fr3_hmfc/launch/fic1_seven.launch.py) defaults to `backend:=gazebo` and `connect:=false`. Hardware mode writes `fic1_robot.urdf`, `fic1_model.urdf` and `fic1_controllers.yaml`. A later device experiment supplies `robot_ip` and explicitly selects `connect:=true`. Its control manager receives the official `franka_hardware/FrankaHardwareInterface` description and the same controller type. `Ctrl+C` stops an early run; the runner's completion marker is `fic1_complete.txt`. An isolated ROS domain and Gazebo partition are recorded per run.

Physical step, controller period and logging interval are separate: physics uses 100 μs or 50 μs, control uses 1 ms of `fr3/robot_time`, controller CSV records each control update and contact CSV records 1 ms intervals with extrema across every physical step. Executor timers write controller data to disk outside `update()`. The wall-time timeout for seven-axis runs is 600 s.

## Robot and environment

| Item | Implementation |
| --- | --- |
| Robot | Single official FR3, seven revolute joints, unloaded flange, no gripper |
| Dynamics | Official bodies, COMs and inertias integrated independently by Gazebo/DART |
| Simulation assumptions | Ideal joints; generated simulation URDF removes friction and collision geometry |
| Task | Flange base $X/Z$ position, plane $z=0.200$ m |
| Posture coordinates | $q_1,q_3,q_5,q_6,q_7$, initialized from measured activation state |
| Nominal posture | $(0,0,0,\pi/2,0)$ for those five coordinates |
| Initial point | $[0.450,0,0.200]^T$ m; initial normal compression 9.98 μm |
| Reference | $p_{d,x}:0.550\to0.750$ m, original 36 s quintic trajectory |
| Gravity | Base/world $[0,0,-9.81]^T$ m/s², supplied once by the backend |
| Effort limits | 87 N·m for joints 1–4; 12 N·m for joints 5–7 |
| Tool and load | Simulation: identity tool/stiffness transforms and zero load; hardware: the measured RobotState fields |

The real URDF retains official physical geometry and joint properties. Hardware tool/load values come from `F_T_EE`, `EE_T_K`, `I_total`, `m_total` and `F_x_Ctotal`; all model calculations use the same state snapshot. Before device experiments, set `initial_preload` to the measured contact preload and calibrate the actual TCP, load and surface so that the base-frame task matches the specified plane and reference. The task geometry is defined in [seven_control](../src/fr3_hmfc/include/fr3_hmfc/fic1_seven.hpp); the activation state provides the posture reference.

## Contact mechanism

The [seven-axis contact system](../src/fr3_hmfc/src/fic1_seven_contact.cpp) reads all seven physical joint positions and velocities, evaluates official flange forward kinematics and applies

$$
\delta=0.200-p_z,\qquad
f=\begin{cases}\max(0,10^6\delta-10^3\dot p_z),&\delta>0,\\0,&\delta\leq0.\end{cases}
$$

The physical wrench is applied to link 7 at the flange, with the moment shift $(p_{\rm flange}-p_{\rm link7})\times[0,0,f]^T$. Joint-state kinematics preserve the physical solver's precision at low velocity. The same plugin publishes physical time even when contact is disabled.

The first second uses a quintic loading coefficient $a(t)=s^3(10-15s+6s^2)$, $s=\operatorname{clip}(t,0,1)$. The motion command rises smoothly while the normal-force command interpolates the known preload $f_0=9.98$ N to $f_d=10$ N:

$$f_c(t)=(1-a(t))f_0+a(t)f_d.$$

Before effort activation, the simulation backend reports the equivalent preload-support command $c-J_z^Tf_0$ in `tau_J_d`; after activation it reports the actual preceding effort command. The controller preserves any difference between the preceding command and its initial model command as $r_0$, then decays it with $(1-a)$. This keeps the first command continuous and retains normal support while motion is enabled. The full-run contact checks use each physical interval's minimum and maximum force, alongside the original $t\geq2$ s force comparison window.

## Interfaces and controller

The path is `FIC1 → ros2_control → hardware backend → Gazebo / FR3`. The simulation [adapter](../src/fr3_hmfc/src/fic1_seven_hardware.cpp) wraps the official Franka Gazebo backend, adds synchronous `fr3/robot_time`, and normalizes its estimated wrench to the environment-on-robot sign. The existing baseline uses the original reaction convention. Applied force truth and estimated force are separate signals.

| Interface | Direction / meaning |
| --- | --- |
| `fr3_joint1/effort` … `fr3_joint7/effort` | Controller → backend, torque excluding gravity |
| Each joint's `position`, `velocity`, `effort` | Backend → controller; full seven-axis state |
| `fr3/robot_model`, `fr3/robot_state` | Official model pointer and RobotState thread-safe box ABI |
| `fr3/robot_time` | Physical/robot elapsed time in seconds |
| `fr3_tcp/force.*`, `torque.*` | Six scalar states, declared in both configurations; stiffness frame K |
| `/joint_states`, `/tf`, `/tf_static`, `/clock` | Standard publishers and Gazebo clock bridge |

The [snapshot semantic adapter](../src/fr3_hmfc/include/fr3_hmfc/franka_snapshot.hpp) binds the official ABI and reads one explicit state per update. The pinned `FrankaRobotModel` caches by wall time and keeps its refresh method private; this small project adapter gives all dynamics calls an identical physical-cycle sample. The controller checks model/joint consistency and timestamp age each update.

Define $y=(p_x,p_z,q_1,q_3,q_5,q_6,q_7)^T$, $A=\partial y/\partial q$ and $b=\dot A\dot q$. The first two acceleration coordinates are $a(t)u_p$, with the original FIC1 $u_p=\ddot p_d+22(\dot p_d-\dot p)+25(p_d-p)$. The remaining five use $100(q_h(0)-q_h)-20\dot q_h$. For $k_f=0$,

$$
\tau_c=c+MA^{-1}(u-b)-J_z^T f_c(t)+(1-a(t))r_0,\qquad
\tau_{\rm plant}=\tau_c+g,\qquad f_d=10.
$$

The full mass matrix includes coupling with the five holding coordinates. With matched support ($r_0=0$), under rigid established contact the external term is $J_z^T(f-f_c)$; $f=f_c$ recovers the desired motion and posture equations. At exact posture, the joint 2/4 equations reduce to the original planar FIC1. Analytic geometric $\dot J\dot q$ uses all seven joint velocities and model joint origins.

Activation reads measured state, the calibrated `initial_normal_force`, and the preceding `tau_J_d`. The stationary initial model command is $c_0-J_{z,0}^Tf_0$; the retained residual is $r_0=\tau_{\rm prev}-\tau_{\rm model}(0)$. Commands obey each joint's effort limit and a 1000 N·m/s slew limit; raw and delivered values are logged. Nonfinite state, invalid/repeated time, stale model state, near-singular mapping, joint limits and a gap above 2 mm after startup return controller `ERROR` and release torque commands to zero. The backend continues its gravity responsibility. Normal deactivation also releases commands.

## Parameters, building and configuration

| Source | Purpose / how changes take effect |
| --- | --- |
| [fic1_parameters.json](../src/fr3_hmfc/config/fic1_parameters.json) | Original trajectory, initial state, control rate and calibrated initial preload; relaunch after changes |
| [fic1_seven.hpp](../src/fr3_hmfc/include/fr3_hmfc/fic1_seven.hpp) | Complete control law, task geometry, posture gains, singularity threshold; rebuild |
| [fic1_seven_controller.cpp](../src/fr3_hmfc/src/fic1_seven_controller.cpp) | Lifecycle, limits, buffered logging; rebuild |
| [fr3_hardware.urdf.xacro](../src/fr3_hmfc/config/fr3_hardware.urdf.xacro) | Composition of official robot and hardware macros; regenerate URDF |
| [fic1_seven.launch.py](../src/fr3_hmfc/launch/fic1_seven.launch.py) | Backend selection, world, hardware and controller configuration; relaunch |
| [fic1_seven_compare.py](../scripts/fic1_seven_compare.py) | Direct comparison with saved hmfc ODE and frozen acceptance thresholds |
| [fic1_seven_plot.py](../scripts/fic1_seven_plot.py) | LaTeX figures and measured-joint motion replay |
| [fic1_seven_audit.py](../scripts/fic1_seven_audit.py) | Offline real/simulation configuration and library checks |

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 run fr3_hmfc fic1_seven_check results/fic1_fr3_20deg/reference/fic1_model.urdf results/fic1_fr3_20deg/reference/fic1_model_checks.csv
python3 scripts/fic1_seven_audit.py --run results/fic1_fr3_preload_startup/final
python3 scripts/fic1_seven_plot.py --run results/fic1_fr3_preload_startup/final
```

## Validation and results

The comparison reads the existing [hmfc FR3 −20° FIC1 ODE CSV](../../hmfc/results/fic1_nac1_iac1_fr3_20deg/fic1/wam_move_kf_0.csv) directly. It maps $p_x=0.450+x_t$, $p_z=0.200$, $\dot p_x=\dot x_t$ and $(\tau_2,\tau_4)=(-\tau_1^{\rm ODE},\tau_2^{\rm ODE})$. No ODE was regenerated. The original ODE has immediate full motion feedback; this experiment smoothly enables motion over 1 s and retains the existing contact preload. Full-run differences and the preselected $t\geq8$ s comparison window are reported separately. Both use the same FIC1 gains, physical parameters and 36 s reference; the seven-axis model explicitly includes finite posture deviations.

| Metric | 100 μs physics | 50 μs physics |
| --- | ---: | ---: |
| All-run maximum position difference (mm) | 28.3 | 28.3 |
| Maximum position difference after 8 s (mm) | 0.0111 | 0.0111 |
| Maximum velocity difference after 8 s (mm/s) | 0.00419 | 0.00422 |
| Minimum raw contact force over full run (N) | 9.58 | 9.78 |
| Maximum raw contact force over full run (N) | 10.1 | 10.1 |
| Maximum separation (mm) | 0 | 0 |
| Maximum force difference after 2 s (N) | 0.00121 | 0.00121 |
| Preceding-command state maximum difference (N m) | 0 | 0 |
| Minimum mapping singular value | 0.101 | 0.101 |
| Limited samples | 0 | 0 |
| Median computation time (μs) | 231 | 233 |
| Maximum computation time (μs) | 682 | 602 |
| Maximum posture deviation (rad) | 6.65e-05 | 7.05e-05 |

The mathematical fixture passed 181 planar reduction states (maximum torque difference $2.13\times10^{-14}$) and 50 perturbed full-seven-axis directional derivative checks (maximum difference $5.03\times10^{-13}$). The actual controller fixture passed seven command / 24 state interfaces, lifecycle/reactivation, explicit snapshots, output order/equality, repeated-time, stale-state and wrist-limit faults. See [model_contract.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/model_contract.txt).

The [offline contract report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json) records the same controller type and library for both backends, seven revolute physical joints, seven effort commands and six real-URDF TCP scalars. The controller library's direct dependencies are independent of Gazebo. Real FCI communication, calibrated sensing, loaded tools and physical control timing are the next device-validation stage.

Data and acceptance reports: [main run](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json), [half-step](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/half_step_final/fic1_validation.json), [no-contact check](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/no_contact/verification.json), [step comparison](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/step_comparison.json). Each run directory contains `fic1_controller.csv`, `fic1_contact.csv`, generated URDF/world/YAML and its exact configuration. The previous offline-adaptation runs remain under `results/fic1_fr3_offline_hardware/`. They provide the before-change startup comparison (21.0 N peak and 0.459 mm separation); the new result directory preserves its own inputs and evidence.

[Reproduction checks](../scripts/fic1_seven_verify.py) also verify the two physical steps and no-contact run; [provenance.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/provenance.json) hashes the saved ODE, sources and run inputs.

[Startup before/after comparison](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/startup_comparison.json) records the reduced force peak and continuous contact in both physical-step runs.

## Result previews

![Seven-axis position tracking](figures/fic1_fr3_preload_startup/position.png)

The normal-position panel shows $(p_z-0.200)$ in micrometres, making the small compliant compression visible.

![Seven-axis contact force](figures/fic1_fr3_preload_startup/contact_force.png)

The filtered wrench estimate settles during startup; the applied force and commanded support remain positive. The force figure uses the same data in both panels: the upper panel covers 0–36 s and the lower panel enlarges 0–2 s. $f_c$ is the interpolated force command; the horizontal $f_d$ line is the final target and existing ODE reaction.

![Recorded seven-axis scene](figures/fic1_fr3_preload_startup/scene.png)

[Recorded seven-axis motion GIF](figures/fic1_fr3_preload_startup/motion.gif) replays all seven measured joint angles at three times simulation speed. It reconstructs the official kinematic chain; the visual surface marks the physical contact plane. [Media checks](figures/fic1_fr3_preload_startup/media_validation.json) record frame count and kinematic agreement.

| Quantity | Preview | Vector figure |
| --- | --- | --- |
| Position tracking | [PNG](figures/fic1_fr3_preload_startup/position.png) | [PDF](figures/fic1_fr3_preload_startup/position.pdf) |
| Velocity tracking | [PNG](figures/fic1_fr3_preload_startup/velocity.png) | [PDF](figures/fic1_fr3_preload_startup/velocity.pdf) |
| Contact force / estimate | [PNG](figures/fic1_fr3_preload_startup/contact_force.png) | [PDF](figures/fic1_fr3_preload_startup/contact_force.pdf) |
| Acceleration input | [PNG](figures/fic1_fr3_preload_startup/control_input.png) | [PDF](figures/fic1_fr3_preload_startup/control_input.pdf) |
| Seven-axis torque | [PNG](figures/fic1_fr3_preload_startup/joint_torque.png) | [PDF](figures/fic1_fr3_preload_startup/joint_torque.pdf) |
| Seven-axis velocity | [PNG](figures/fic1_fr3_preload_startup/joint_velocity.png) | [PDF](figures/fic1_fr3_preload_startup/joint_velocity.pdf) |
| Seven-axis position | [PNG](figures/fic1_fr3_preload_startup/joint_position.png) | [PDF](figures/fic1_fr3_preload_startup/joint_position.pdf) |
| Posture / task mapping | [PNG](figures/fic1_fr3_preload_startup/posture.png) | [PDF](figures/fic1_fr3_preload_startup/posture.pdf) |
| Direct ODE difference | [PNG](figures/fic1_fr3_preload_startup/ode_difference.png) | [PDF](figures/fic1_fr3_preload_startup/ode_difference.pdf) |

Plots use LaTeX text and 3.50 in single-column or 7.16 in double-column widths. FIC1 has fixed gains and the true normal. Sources, decisions and reproduction state are recorded in the [Chinese handoff](handoff/1121-3-fic1-preload-startup/PROGRESS.md).
