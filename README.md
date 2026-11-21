# Franka FR3 — ROS 2 / Gazebo motion and force control

[English](README.md) | [简体中文](docs/zh-cn/README.md)

## Project overview

This workspace evaluates controllers from [TCST26-1104](../hmfc/docs/TCST26-1104.md) using ROS 2 Jazzy, Gazebo Harmonic and the official Franka FR3 description and dynamics. It contains the original seven-axis simulation baseline and a torque-driven planar FIC1 experiment matched to the MATLAB FR3 −20° scenario.

| Simulation | Robot / contact | Purpose |
| --- | --- | --- |
| Official baseline | Single unloaded seven-axis FR3, no gripper | Official impedance example, gravity hold, state/model and wrench interfaces |
| FIC1 FR3 −20° | Joints 2/4 active, five ideal locks, unilateral compliant flange–plane contact | Independent Gazebo physics compared with the MATLAB rigid ODE |

The FIC1 package is isolated under `src/fr3_hmfc`; the five upstream repositories retain their pinned revisions. The existing visualization patch is the baseline's sole upstream modification.

## Quick start

From the workspace root, initialize source submodules and build:

```bash
git submodule update --init --recursive
./scripts/build.sh
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --output results/fic1_repeat
python3 scripts/fic1_compare.py --run results/fic1_repeat
```

The runner activates FIC1, records a 36 s experiment and stops its child processes. Select a fresh output directory; `--gui` opens Gazebo. Each run selects an isolated ROS domain and Gazebo partition. See the [FIC1 guide](docs/fic1-fr3-20deg.md) for model assumptions, reference generation, interfaces and plotting.

Run the original official examples separately:

```bash
source scripts/simulation_env.sh
ros2 launch franka_gazebo_bringup visualize_franka_robot.launch.py
# Stop the previous launch before starting this example.
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller
```

Append `rviz:=false 'gz_args:=-r -s empty.sdf'` for the headless impedance example. The baseline environment uses domain 83, localhost discovery and its dedicated Gazebo partition.

## Project structure

```text
src/fr3_hmfc/                 FIC1 controller, physical-time adapter, contact system and launch
src/franka_ros2/              Pinned official ROS 2 stack and existing visualization patch
src/franka_description/       Official FR3 geometry and inertias
src/libfranka/                Official offline model library
src/gz_ros2_control/          Standard Gazebo / ros2_control integration
src/ros2_control/             Pinned control framework
scripts/                     Build, FIC1 reference/run/comparison/plot/evidence tools and baseline probes
results/fic1_fr3_20deg/       MATLAB reference, accepted Gazebo runs and diagnostic data
docs/                        Bilingual simulation and interface reports, figures and animation
docs/handoff/                Chinese task plans and progress
evidence/                    Original platform verification and pinned source records
```

## Simulation guides

- [FIC1 FR3 −20°: running, modeling, interfaces and results](docs/fic1-fr3-20deg.md)
- [Official baseline control and dynamics interfaces](docs/INTERFACES.md)
- [FIC1 task progress](docs/handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md)
- [Original deployment plan](PLAN.md) and [progress](PROGRESS.md)

## Simulation results

### FIC1 FR3 −20°

On 2026-11-21, the independent MATLAB ODE and both complete Gazebo runs passed the planned comparison checks. FIC1 uses the true normal, $k_p=25$, $k_v=22$, $k_f=0$, a 10 N reaction target and the original 36 s quintic trajectory. Its starting position is $[0.450,0,0.200]^T$ m and final target is $[0.750,0,0.200]^T$ m. The −20° label identifies the MATLAB comparison scenario; FIC1's geometry is known.

| Metric against MATLAB ODE | 100 μs physics | 50 μs physics |
| --- | ---: | ---: |
| Maximum Cartesian position difference (mm) | 0.0574 | 0.0558 |
| Maximum Cartesian velocity difference (mm/s) | 0.672 | 0.491 |
| Maximum force difference after 50 ms (N) | 0.0593 | 0.0292 |

The 181 dynamics/control checks differed by at most $4.62\times10^{-13}$. Each Gazebo run contains 36,001 synchronous 1 ms controller samples. The main run maintained positive contact, ended with 0.00446 mm tangential error and 10.0 N reaction, and stayed inside the active-joint limits. The two physics steps differed by at most 2.11 μm in position. Exact sample counts, versions, identifiers and raw evidence retain full precision.

![FIC1 Gazebo versus ODE](docs/figures/fic1_fr3_20deg/fic1_comparison.png)

[Measured-state animation](docs/figures/fic1_fr3_20deg/fic1_motion.gif) · [All required curves and vector PDFs](docs/fic1-fr3-20deg.md#results-and-preview) · [Main validation](results/fic1_fr3_20deg/gazebo/fic1_validation.json) · [Source/data manifest](results/fic1_fr3_20deg/fic1_provenance.json)

The compliant plant uses a frictionless point–plane spring and damper, with 9.98 N initial preload. Native Gazebo dynamics integrate the torque-driven robot. The contact point uses physical joint states to retain precision at low speed, and the controller uses a synchronous physical-time state. The [guide](docs/fic1-fr3-20deg.md) explains these implementation choices and the differences from the rigid ODE.

### Official baseline

The 2026-11-19 baseline verified Gazebo/RViz visualization, active joint impedance, gravity hold, model/state interfaces and a known-force wrench experiment. A clean rebuild of the 19 original packages completed on 2026-11-21 in 204 s. The build script now also selects `fr3_hmfc`; the new package was independently compiled and run in this task.

| Check | Saved result |
| --- | --- |
| Official impedance | 17.3 s simulated, maximum joint speed 0.544 rad/s; [report](evidence/impedance.json) |
| Gravity hold | Zero-command official controller, 5.84 s simulated, negligible drift; [report](evidence/gravity-hold.json) |
| Dynamics | Finite $M,c,g$, pose and Jacobians; positive definite $M$; [report](evidence/model-validation.json) |
| Wrench convention | Applied world +Z 30 N gave a median base estimate Z = −30.0 N; [report](evidence/wrench-validation.json) |
| GUI and TF | [Gazebo](evidence/impedance-gazebo.png), [RViz](evidence/impedance-rviz.png); world-to-flange TF checked |
| Clean rebuild | Source paths, model and library checks; [installation record](evidence/rebuild-validation.txt) |

The baseline Franka backend adds gravity and produces synthetic Franka state fields with a residual-based wrench estimate. FIC1's generic two-axis backend instead receives total torque, and its contact system records the force applied to the physical plant. Both conventions are detailed in their interface reports. The original timing configuration uses 1 ms physics and 1000 Hz control; baseline topic delivery showed repeated stamps and gaps up to 19 ms. Hard-real-time operation, real hardware, calibrated tools/payloads and seven-axis contact-control experiments are future validation stages.

The [saved visualization patch](patches/0001-visualization-gazebo-model.patch) selects the official simulation URDF, uses RViz frame `world` and removes a duplicate joint-state publisher. It is committed in the franka_ros2 submodule on `local/fr3-simulation`; transferring this pinned commit to another machine requires an accessible repository containing that commit. Shutdown may require launch's Gazebo SIGTERM escalation; the FIC1 runner also cleans up its remaining child processes.

## Versions and installation

| Component | Verified version |
| --- | --- |
| Ubuntu / architecture | 24.04.5 LTS / x86_64 |
| ROS / Gazebo | Jazzy / Harmonic, gz-sim 8.15.0 |
| franka_ros2 / franka_description | 3.6.1 / 2.9.0 |
| libfranka | 0.20.5 |
| ros2_control / gz_ros2_control | 4.50.0 / 1.2.20 |
| realtime_tools / Pinocchio / ros_gz | 3.10.1 / 4.1.0 / 1.0.25 |
| GCC / CMake | 13.3.0 / 3.28.3 |

Exact commits are in [sources.repos](evidence/sources.repos), binary versions in [key-packages.txt](evidence/key-packages.txt), and the original apt list in [required-apt-packages.txt](evidence/required-apt-packages.txt). Build parallelism is limited to two package workers and two compiler jobs per worker. Single-arm simulation uses the official libraries while optional mobile, camera and gripper packages remain outside the selected build.
