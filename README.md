# Franka FR3 — ROS 2 / Gazebo motion and force control

[English](README.md) | [简体中文](docs/zh-cn/README.md)

## Project overview

This workspace evaluates controllers from [TCST26-1104](../hmfc/docs/TCST26-1104.md) using ROS 2 Jazzy, Gazebo Harmonic and the official Franka FR3 description and dynamics. It contains the original seven-axis baseline, the ideal-lock FIC1 benchmark and a seven-active-joint FIC1 controller with an offline real-FR3 backend configuration.

| Simulation | Robot / contact | Purpose |
| --- | --- | --- |
| Official baseline | Single unloaded seven-axis FR3, no gripper | Official impedance example, gravity hold, state/model and wrench interfaces |
| FIC1 FR3 −20° | Joints 2/4 active, five ideal locks, unilateral compliant flange–plane contact | Independent Gazebo physics compared with the MATLAB rigid ODE |
| Seven-axis FIC1 | Seven active joints, five controlled posture coordinates, compliant flange contact | Same controller plugin and gravity-free torque contract for Gazebo and real-backend configuration |
| FIC1 spherical tool | Seven active joints, rigid ball and stem, compliant sphere–plane contact | Loaded TCP control, physical contact and tool/wrist clearance |
| IAC1 spherical tool −20° | Same seven-axis spherical tool and compliant contact as FIC1 | Online normal estimation and comparison with the MATLAB rigid ODE |
| IAC1E2 spherical tool −20° | Seven-axis FR3 with the same preloaded sphere | Normal estimation and direct force feedback at $k_f=1$, compared with the loaded MATLAB ODE |
| AC1E2 spherical tool, 0° and −20° | Same seven-axis FR3 and preloaded sphere | Classical task-error adaptation with direct force feedback |
| IAC1E2 spherical tool, 0° | Same seven-axis FR3 and preloaded sphere | Correct initial normal with 100 mm initial motion error |

The controllers share `src/fr3_hmfc`; the five upstream repositories retain their pinned revisions. The existing visualization patch is the baseline's sole upstream modification.

## Quick start

From the workspace root, initialize source submodules and build:

```bash
git submodule update --init --recursive
./scripts/build.sh
source scripts/simulation_env.sh
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results/fic1_fr3_20deg/reference
python3 scripts/fic1_run.py --output results/fic1_repeat
python3 scripts/fic1_compare.py --run results/fic1_repeat
```

For the Gazebo GUI, use a separate output directory:

```bash
python3 scripts/fic1_run.py --gui --output results/fic1_gui
```

The runner activates FIC1, records a 36 s experiment and stops its child processes. Select a fresh output directory. Each run selects an isolated ROS domain and Gazebo partition. See the [FIC1 guide](docs/fic1-fr3-20deg.md) for model assumptions, reference generation, interfaces and plotting.

Run the seven-axis hardware-adapted experiment and compare directly with the existing hmfc ODE:

```bash
python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat
python3 scripts/fic1_seven_compare.py --run results/fic1_preload_repeat
```

See the [seven-axis guide](docs/fic1-offline-hardware.md) for offline hardware generation, half-step/no-contact checks, startup differences and seven-axis figures.

Run the new rigid spherical tool contact experiment:

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1_sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui_manual"
```

The window stays open after the trajectory. The [spherical-tool guide](docs/sphere-tool.md) provides the reviewed geometry, loaded model, reproduction commands, contact/clearance validation and all required curves. For a headless run, use `python3 scripts/fic1_run.py --spherical-tool --output results/fic1_sphere_repeat`.

Run the original official examples separately:

```bash
source scripts/simulation_env.sh
ros2 launch franka_gazebo_bringup visualize_franka_robot.launch.py
# Stop the previous launch before starting this example.
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller
```

Append `rviz:=false 'gz_args:=-r -s empty.sdf'` for the headless impedance example. The baseline environment uses domain 83, localhost discovery and its dedicated Gazebo partition.

Run IAC1 with a −20° initial normal error.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1_sphere.launch.py gui:=true output_dir:="$PWD/results/iac1_sphere_gui_manual"
```

See the [IAC1 spherical-tool guide](docs/iac1-fr3-20deg.md) for reproduction and plotting commands.

For the direct force feedback case, run `ros2 launch fr3_hmfc iac1e2_sphere.launch.py gui:=true`. See the [IAC1E2 guide](docs/iac1e2-fr3-20deg.md) and [Gazebo–MATLAB comparison](docs/iac1e2-gazebo-matlab.md).

Run either AC1E2 case from the workspace root.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc ac1e2_sphere.launch.py gui:=true initial_angle_deg:=0 output_dir:="$PWD/results/ac1e2_0deg_gui"
# Stop the 0° launch before running the −20° case.
ros2 launch fr3_hmfc ac1e2_sphere.launch.py gui:=true initial_angle_deg:=-20 output_dir:="$PWD/results/ac1e2_20deg_gui"
```

The [AC1E2 guide](docs/ac1e2-fr3.md) and [IAC1E2 0° guide](docs/iac1e2-fr3-0deg.md) provide individual runs and plots. The [paired comparison](docs/ac1e2-iac1e2-comparison.md) includes the FIC1 baseline, both physics steps and the MATLAB ODE.

## Project structure

```text
src/fr3_hmfc/                 FIC1/IAC1 controller, physical-time adapter, contact system and launch
src/franka_ros2/              Pinned official ROS 2 stack and existing visualization patch
src/franka_description/       Official FR3 geometry and inertias
src/libfranka/                Official offline model library
src/gz_ros2_control/          Standard Gazebo / ros2_control integration
src/ros2_control/             Pinned control framework
scripts/                     Build, FIC1 reference/run/comparison/plot/evidence tools and baseline probes
config/                      Versioned build package selection
results/fic1_fr3_20deg/       MATLAB reference, accepted ideal-lock runs and diagnostic data
results/fic1_fr3_preload_startup/  Preload-matched seven-axis runs and hardware/interface evidence
results/fic1_fr3_offline_hardware/  Original seven-axis startup comparison archive
docs/                        Bilingual simulation and interface reports, figures and animation
docs/handoff/                Chinese task plans and progress
evidence/                    Original platform verification and pinned source records
```

## Simulation guides

- [FIC2A3 spherical tool with intrinsic position and pitch references](docs/fic2a3-fr3-20deg.md)
- [IAC1 spherical tool −20°: contact, estimation and MATLAB comparison](docs/iac1-fr3-20deg.md)
- [FIC1 rigid spherical tool: contact, validation and preview](docs/sphere-tool.md)
- [IAC1 tracking 020: articulated Gazebo model and initial pose](docs/iac1-tracking-020-model.md)
- [IAC1E2 020: vertical force regulation with zero tangential displacement](docs/iac1e2-020-regulation.md)
- [IAC1E2 020: friction robustness under matched tangential disturbances](docs/iac1e2-020-friction.md)
- [Seven-axis FIC1 and offline FR3 hardware adaptation](docs/fic1-offline-hardware.md)

- [FIC1 FR3 −20°: running, modeling, interfaces and results](docs/fic1-fr3-20deg.md)
- [Official baseline control and dynamics interfaces](docs/INTERFACES.md)
- [FIC1 task progress](docs/handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md)
- [Original deployment plan](docs/handoff/1119-1-deployment/PLAN.md) and [progress](docs/handoff/1119-1-deployment/PROGRESS.md)

## Simulation results

### Paired AC1E2 and IAC1E2 comparison

At 50 μs, AC1E2 and IAC1E2 stayed within ±1° from 1.06 s and 1.54 s, respectively, when initialized at −20°. With a 0° initial error, their peak angle drifts were 11.9° and 0.000725°. [Paired results, FIC1 reference and MATLAB checks](docs/ac1e2-iac1e2-comparison.md)


### FR3 spherical-tool contact

FIC1 and IAC1 maintained contact throughout the 36 s trajectory. In the 50 μs runs, FIC1 produced a 9.73–10.1 N reaction range and a 3.10 μm final tangential error. IAC1 produced a 9.18–10.1 N reaction range and a 3.12 μm final tangential error. Its effective normal error started at −20° and stayed within ±1° from 1.58 s, compared with 1.43 s in the MATLAB ODE.

[FIC1 report](docs/sphere-tool.md) · [IAC1 report](docs/iac1-fr3-20deg.md)

#### FIC1 spherical tool

![FIC1 Ball-center position](docs/figures/fic1_spherical_tool/position.png)

![FIC1 Contact force](docs/figures/fic1_spherical_tool/contact_force.png)

#### IAC1 spherical tool −20°

![IAC1 Ball-center position](docs/figures/iac1_fr3_20deg/iac1_position.png)

![IAC1 Contact force](docs/figures/iac1_fr3_20deg/iac1_contact_force.png)

![IAC1 effective angle, internal angle and momentum correction](docs/figures/iac1_fr3_20deg/iac1_adaptation.png)

#### Full curves and replays

| Signal | FIC1 | IAC1 −20° |
| --- | --- | --- |
| Ball-center position | [PNG](docs/figures/fic1_spherical_tool/position.png) · [PDF](docs/figures/fic1_spherical_tool/position.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_position.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_position.pdf) |
| Ball-center velocity | [PNG](docs/figures/fic1_spherical_tool/velocity.png) · [PDF](docs/figures/fic1_spherical_tool/velocity.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_velocity.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_velocity.pdf) |
| Contact force | [PNG](docs/figures/fic1_spherical_tool/contact_force.png) · [PDF](docs/figures/fic1_spherical_tool/contact_force.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_contact_force.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_contact_force.pdf) |
| Control input | [PNG](docs/figures/fic1_spherical_tool/control_input.png) · [PDF](docs/figures/fic1_spherical_tool/control_input.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_control_input.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_control_input.pdf) |
| Seven-axis torque | [PNG](docs/figures/fic1_spherical_tool/joint_torque.png) · [PDF](docs/figures/fic1_spherical_tool/joint_torque.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_joint_torque.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_joint_torque.pdf) |
| Seven-axis velocity | [PNG](docs/figures/fic1_spherical_tool/joint_velocity.png) · [PDF](docs/figures/fic1_spherical_tool/joint_velocity.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_joint_velocity.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_joint_velocity.pdf) |
| Seven-axis position | [PNG](docs/figures/fic1_spherical_tool/joint_position.png) · [PDF](docs/figures/fic1_spherical_tool/joint_position.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_joint_position.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_joint_position.pdf) |
| Posture and task mapping | [PNG](docs/figures/fic1_spherical_tool/posture.png) · [PDF](docs/figures/fic1_spherical_tool/posture.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_posture.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_posture.pdf) |
| Compression and clearance | [PNG](docs/figures/fic1_spherical_tool/clearance.png) · [PDF](docs/figures/fic1_spherical_tool/clearance.pdf) | [PNG](docs/figures/iac1_fr3_20deg/iac1_clearance.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_clearance.pdf) |
| Adaptive parameters | — | [PNG](docs/figures/iac1_fr3_20deg/iac1_adaptation.png) · [PDF](docs/figures/iac1_fr3_20deg/iac1_adaptation.pdf) |
| Gazebo contact scene | [PNG](docs/figures/fic1_spherical_tool/gazebo_contact_closeup.png) | [PNG](docs/figures/iac1_fr3_20deg/iac1_gazebo_contact.png) |
| Measured-state replay | [GIF](docs/figures/fic1_spherical_tool/motion.gif) | [GIF](docs/figures/iac1_fr3_20deg/iac1_motion.gif) |

#### FIC2A3 spherical tool

FIC2A3 adds tool-pitch tracking to the same preloaded sphere–plane case. The 50 μs run maintained contact at 9.73–10.1 N and reached a final tangential error of 11.6 μm and a final pitch error of $5.88\times10^{-5}$ rad. [Full curves and validation](docs/fic2a3-fr3-20deg.md) · [Measured-state replay](docs/figures/fic2a3_fr3_20deg/fic2a3_motion.gif)

![FIC2A3 tool pitch and pitch rate](docs/figures/fic2a3_fr3_20deg/fic2a3_pitch.png)

### Seven-axis FIC1 offline hardware adaptation

The same `Fic1SevenController` shared library passed seven-axis Gazebo contact runs and offline official-hardware interface checks. Preload-matched support now keeps the full 36 s run in contact: force ranges from 9.58 to 10.1 N, with zero separation and zero effort/slew limiting. The preceding-command state agrees exactly with the delivered torque. The maximum posture deviation is $6.65\times10^{-5}$ rad. With the original 1 s motion startup, the full-run position difference from the saved hmfc ODE is 28.3 mm; from 8 s onward, maximum position/velocity differences are 0.0111 mm / 0.00419 mm/s. Force differs by at most 0.00121 N after 2 s.

The local backend supplies gravity once, publishes physical `robot_time`, preserves the preload support through activation and mirrors the preceding effort command in `tau_J_d`. It also normalizes the estimated external-wrench sign. The generated real configuration uses the official hardware macros and the identical controller plugin. [Full bilingual report and seven-axis curves](docs/fic1-offline-hardware.md) · [motion GIF](docs/figures/fic1_fr3_preload_startup/motion.gif) · [main acceptance](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json) · [offline contract](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json).


### FIC1 FR3 −20°

On 2026-11-21, the independent MATLAB ODE and both complete Gazebo runs passed the planned comparison checks. FIC1 uses the true normal, $k_p=25$, $k_v=22$, $k_f=0$, a 10 N reaction target and the original 36 s quintic trajectory. Its starting position is $[0.450,0,0.200]^T$ m and final target is $[0.750,0,0.200]^T$ m. The −20° label identifies the MATLAB comparison scenario; FIC1's geometry is known.

The 100 μs and 50 μs runs differed from the ODE in position by at most 0.0574 mm and 0.0558 mm, respectively. [Ideal-lock benchmark results, figures and replay](docs/fic1-fr3-20deg.md#results-and-preview).

### Official baseline

The 2026-11-19 baseline verified Gazebo/RViz visualization, active joint impedance, gravity hold, model/state interfaces and a known-force wrench experiment. A clean rebuild of the 19 original packages completed on 2026-11-21 in 204 s. The build script now also selects `fr3_hmfc`; the package has passed its separate build and simulation checks.

| Check | Saved result |
| --- | --- |
| Official impedance | 17.3 s simulated, maximum joint speed 0.544 rad/s; [report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance.json) |
| Gravity hold | Zero-command official controller, 5.84 s simulated, negligible drift; [report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/gravity-hold.json) |
| Dynamics | Finite $M,c,g$, pose and Jacobians; positive definite $M$; [report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/model-validation.json) |
| Wrench convention | Applied world +Z 30 N gave a median base estimate Z = −30.0 N; [report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/wrench-validation.json) |
| GUI and TF | [Gazebo](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance-gazebo.png), [RViz](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance-rviz.png); world-to-flange TF checked |
| Clean rebuild | Source paths, model and library checks; [installation record](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/rebuild-validation.txt) |

The baseline Franka backend adds gravity and produces synthetic Franka state fields with a residual-based wrench estimate. FIC1's generic two-axis backend instead receives total torque, and its contact system records the force applied to the physical plant. The seven-axis FIC1 adapter uses the official gravity backend and a normalized environment-on-robot wrench. These conventions are detailed in their interface reports. The original timing configuration uses 1 ms physics and 1000 Hz control; baseline topic delivery showed repeated stamps and gaps up to 19 ms. Hard-real-time operation, real hardware and calibrated tools/payloads are future device-validation stages.

The [saved visualization patch](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/patches/0001-visualization-gazebo-model.patch) selects the official simulation URDF, uses RViz frame `world` and removes a duplicate joint-state publisher. It is committed in the franka_ros2 submodule on `local/fr3-simulation`; transferring this pinned commit to another machine requires an accessible repository containing that commit. Shutdown may require launch's Gazebo SIGTERM escalation; the FIC1 runner also cleans up its remaining child processes.

## Simulation catalog

| Simulation | Case and timing | Run command | Output directory | Results |
| --- | --- | --- | --- | --- |
| FIC2A3 spherical tool | Intrinsic position and pitch, 50 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --fic2a3 --output results/fic2a3_repeat` | `results/fic2a3_repeat/` | [Validation](docs/fic2a3-fr3-20deg.md#validation-and-results) |
| IAC1 spherical tool | −20° initial error, 50 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --iac1 --output results/iac1_repeat` | `results/iac1_repeat/` | [ODE comparison](docs/iac1-fr3-20deg.md#validation-and-results) |
| IAC1E2 spherical tool | −20° initial error, $k_f=1$, 50 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --iac1e2 --output results/iac1e2_repeat` | `results/iac1e2_repeat/` | [ODE comparison](docs/iac1e2-gazebo-matlab.md) |
| FIC1 spherical tool | Seven active joints; 50 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --spherical-tool --output results/fic1_sphere_repeat` | `results/fic1_sphere_repeat/` | [Accepted run](results/fic1_spherical_tool/final/fic1_validation.json) |
| Seven-axis FIC1 | Seven active joints, 100 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat` | `results/fic1_preload_repeat/` | [Accepted run](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json) |
| FIC1 main run | FR3 −20°; 100 μs physics, 1 ms control, 36 s duration | `python3 scripts/fic1_run.py --output results/fic1_repeat` | `results/fic1_repeat/` | [Accepted main run](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json) |
| FIC1 half-step run | Same control and reference, 50 μs physics | `python3 scripts/fic1_run.py --physics-step 0.00005 --output results/fic1_half_repeat` | `results/fic1_half_repeat/` | [Accepted half-step run](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json) |
| Official joint impedance | Seven-axis FR3 without a gripper, free-space motion | `ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller` | `evidence/ros-logs/` | [Baseline report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance.json) |

Controller experiment data belong in `results/<experiment>/`, post-processing scripts in `scripts/`, and bilingual reports, figures and animations in `docs/`. `results/`, `evidence/` and `patches/` are local, Git-ignored directories. Historical data links point to a fixed commit. New runs generate local data, and figures and animations remain in the current documentation. The build reads [config/build-packages.txt](config/build-packages.txt) and creates `evidence/` for its log. The quick-start restore command retrieves the archived comparison reference. To retrieve all archived data and patches into a fresh checkout, run:

```bash
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results evidence patches
```

## Documentation

- [Seven-axis FIC1, offline hardware configuration and validation](docs/fic1-offline-hardware.md)

- [Controller design (TCST26-1104)](../hmfc/docs/TCST26-1104.md)
- [MATLAB simulation project](../hmfc/README.md)
- [FIC1 model, interfaces, parameters and reproduction](docs/fic1-fr3-20deg.md)
- [Baseline interfaces](docs/INTERFACES.md)

### Versions and installation

| Component | Verified version |
| --- | --- |
| Ubuntu / architecture | 24.04.5 LTS / x86_64 |
| ROS / Gazebo | Jazzy / Harmonic, gz-sim 8.15.0 |
| franka_ros2 / franka_description | 3.6.1 / 2.9.0 |
| libfranka | 0.20.5 |
| ros2_control / gz_ros2_control | 4.50.0 / 1.2.20 |
| realtime_tools / Pinocchio / ros_gz | 3.10.1 / 4.1.0 / 1.0.25 |
| GCC / CMake | 13.3.0 / 3.28.3 |

Exact commits are in [sources.repos](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos), binary versions in [key-packages.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/key-packages.txt), and the original apt list in [required-apt-packages.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/required-apt-packages.txt). Build parallelism is limited to two package workers and two compiler jobs per worker. Single-arm simulation uses the official libraries while optional mobile, camera and gripper packages remain outside the selected build.
