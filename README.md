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

The FIC1 and IAC1 implementations share `src/fr3_hmfc`; the five upstream repositories retain their pinned revisions. The existing visualization patch is the baseline's sole upstream modification.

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

- [IAC1 spherical tool −20°: contact, estimation and MATLAB comparison](docs/iac1-fr3-20deg.md)
- [FIC1 rigid spherical tool: contact, validation and preview](docs/sphere-tool.md)
- [Seven-axis FIC1 and offline FR3 hardware adaptation](docs/fic1-offline-hardware.md)

- [FIC1 FR3 −20°: running, modeling, interfaces and results](docs/fic1-fr3-20deg.md)
- [Official baseline control and dynamics interfaces](docs/INTERFACES.md)
- [FIC1 task progress](docs/handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md)
- [Original deployment plan](docs/handoff/1119-1-deployment/PLAN.md) and [progress](docs/handoff/1119-1-deployment/PROGRESS.md)

## Simulation results

### IAC1 spherical tool −20°

Both 36 s Gazebo runs maintained sphere–plane contact. The −20° angle error stayed within ±1° from 1.58 s, compared with 1.43 s in the MATLAB ODE. From 8 s, the main run differed from the ODE by at most 15.6 μm in position and 13.3 μm/s in velocity. [Full results](docs/iac1-fr3-20deg.md)

### FIC1 rigid spherical tool

The approved 20 mm radius ball is fixed 80 mm from the flange, with its mass and TCP included in the seven-axis model. Both 36 s runs passed at 50/25 μs physics: main-run force is 9.73–10.1 N, final tangential error is 3.10 μm, and the paired trajectories differ by at most 0.874 μm. Minimum flange/stem clearances are 79.6/22.1 mm; a bound covering motion between mesh samples gives at least 36.4 mm distal clearance. All seven axes passed their limits with zero limiting and separation. [Bilingual report and curves](docs/sphere-tool.md) · [actual Gazebo contact](docs/figures/fic1_spherical_tool/gazebo_contact_closeup.png) · [main validation](results/fic1_spherical_tool/final/fic1_validation.json).

### Seven-axis FIC1 offline hardware adaptation

The same `Fic1SevenController` shared library passed seven-axis Gazebo contact runs and offline official-hardware interface checks. Preload-matched support now keeps the full 36 s run in contact: force ranges from 9.58 to 10.1 N, with zero separation and zero effort/slew limiting. The preceding-command state agrees exactly with the delivered torque. The maximum posture deviation is $6.65\times10^{-5}$ rad. With the original 1 s motion startup, the full-run position difference from the saved hmfc ODE is 28.3 mm; from 8 s onward, maximum position/velocity differences are 0.0111 mm / 0.00419 mm/s. Force differs by at most 0.00121 N after 2 s.

The local backend supplies gravity once, publishes physical `robot_time`, preserves the preload support through activation and mirrors the preceding effort command in `tau_J_d`. It also normalizes the estimated external-wrench sign. The generated real configuration uses the official hardware macros and the identical controller plugin. [Full bilingual report and seven-axis curves](docs/fic1-offline-hardware.md) · [motion GIF](docs/figures/fic1_fr3_preload_startup/motion.gif) · [main acceptance](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json) · [offline contract](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json).


### FIC1 FR3 −20°

On 2026-11-21, the independent MATLAB ODE and both complete Gazebo runs passed the planned comparison checks. FIC1 uses the true normal, $k_p=25$, $k_v=22$, $k_f=0$, a 10 N reaction target and the original 36 s quintic trajectory. Its starting position is $[0.450,0,0.200]^T$ m and final target is $[0.750,0,0.200]^T$ m. The −20° label identifies the MATLAB comparison scenario; FIC1's geometry is known.

| Metric against MATLAB ODE | 100 μs physics | 50 μs physics |
| --- | ---: | ---: |
| Maximum Cartesian position difference (mm) | 0.0574 | 0.0558 |
| Maximum Cartesian velocity difference (mm/s) | 0.672 | 0.491 |
| Maximum force difference after 50 ms (N) | 0.0593 | 0.0292 |

The 181 dynamics/control checks differed by at most $4.62\times10^{-13}$. Each Gazebo run contains 36,001 synchronous 1 ms controller samples. The main run maintained positive contact, ended with 0.00446 mm tangential error and 10.0 N reaction, and stayed inside the active-joint limits. The two physics steps differed by at most 2.11 μm in position. Exact sample counts, versions, identifiers and raw evidence retain full precision.

![FIC1 Gazebo versus ODE](docs/figures/fic1_fr3_20deg/fic1_comparison.png)

[Measured-state animation](docs/figures/fic1_fr3_20deg/fic1_motion.gif) · [All required curves and vector PDFs](docs/fic1-fr3-20deg.md#results-and-preview) · [Main validation](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json) · [Source/data manifest](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_provenance.json)

The compliant plant uses a frictionless point–plane spring and damper, with 9.98 N initial preload. Native Gazebo dynamics integrate the torque-driven robot. The contact point uses physical joint states to retain precision at low speed, and the controller uses a synchronous physical-time state. The [guide](docs/fic1-fr3-20deg.md) explains these implementation choices and the differences from the rigid ODE.

#### Result figures and animation

The figures provide PNG previews and vector PDFs for manuscript layout. FIC1 uses a known normal and fixed gains; the curves describe joints 2/4 and the contact process.

| Quantity | Preview | Vector figure |
| --- | --- | --- |
| Position tracking | [PNG](docs/figures/fic1_fr3_20deg/fic1_position.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_position.pdf) |
| Velocity tracking | [PNG](docs/figures/fic1_fr3_20deg/fic1_velocity.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_velocity.pdf) |
| Contact-force tracking | [PNG](docs/figures/fic1_fr3_20deg/fic1_contact_force.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_contact_force.pdf) |
| Acceleration command | [PNG](docs/figures/fic1_fr3_20deg/fic1_acceleration_command.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_acceleration_command.pdf) |
| Cartesian force command | [PNG](docs/figures/fic1_fr3_20deg/fic1_cartesian_force.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_cartesian_force.pdf) |
| Joint torque | [PNG](docs/figures/fic1_fr3_20deg/fic1_joint_torque.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_joint_torque.pdf) |
| Joint velocity | [PNG](docs/figures/fic1_fr3_20deg/fic1_joint_velocity.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_joint_velocity.pdf) |
| Joint position | [PNG](docs/figures/fic1_fr3_20deg/fic1_joint_position.png) | [PDF](docs/figures/fic1_fr3_20deg/fic1_joint_position.pdf) |

![Scene reconstructed from measured states](docs/figures/fic1_fr3_20deg/fic1_scene.png)

![Animation of the measured Gazebo trajectory](docs/figures/fic1_fr3_20deg/fic1_motion.gif)

The scene and GIF reconstruct the full 36 s trajectory from measured Gazebo joint states and contact force. Sources are the [controller CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_controller.csv), [contact CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_contact.csv) and [MATLAB ODE CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/reference/fic1_ode.csv). The [plotting script](scripts/fic1_plot.py) generates the figures and animation; the [comparison script](scripts/fic1_compare.py) generates the acceptance reports.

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
| IAC1 spherical tool | −20° initial error, 50 μs physics, 1 ms control, 36 s | `python3 scripts/fic1_run.py --iac1 --output results/iac1_repeat` | `results/iac1_repeat/` | [ODE comparison](docs/iac1-fr3-20deg.md#validation-and-results) |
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
