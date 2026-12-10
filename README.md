# Franka FR3 — ROS 2 / Gazebo motion and force control

[English](README.md) | [简体中文](docs/zh-cn/README.md)

## Project overview

[MATLAB rigid-contact simulations](matlab/README.md) reproduce the seven planar FR3 cases in Section IV-A of TCST26-IAC2E2-U1.

This workspace evaluates the [TCST26-1104 controllers](../hmfc/docs/TCST26-1104.md) on a spherical-tool FR3 using ROS 2 Jazzy, Gazebo Harmonic and the official Franka model. The experiments cover trajectory tracking, normal estimation, force feedback and stationary force regulation.

## Quick start

From the workspace root, initialize the pinned submodules, build and start the default FIC1 simulation.

```bash
git submodule update --init --recursive
./scripts/build.sh
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --output results/fic1_sphere_repeat
```

The runner records 36 s and closes Gazebo. Choose a fresh output directory. To keep the GUI open after recording, launch the case directly.

```bash
ros2 launch fr3_hmfc cartesian-fic1-sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui"
```

## Project structure

| Path | Contents |
| --- | --- |
| [src/fr3_hmfc](src/fr3_hmfc/) | Controllers, Gazebo adapters and launch entries |
| [src/fr3_hmfc/config](src/fr3_hmfc/config/) | Case YAML, robot descriptions and scenes |
| [config](config/) | Selected build packages |
| [scripts](scripts/) | Build, batch runs, validation and plotting |
| [docs/reports](docs/reports/) | Bilingual simulation guides and validation reports |
| [docs/figures](docs/figures/), [docs/handoff](docs/handoff/) | Figures and task history |
| `results/`, `evidence/` | Local run data and build or validation logs |

## Simulation guides

Run an entry with `ros2 launch fr3_hmfc <launch-file>` after sourcing the workspace. The default FIC2, AC2E2 and IAC2E2 cases record 8 s. The other standard tracking cases record 36 s. The exp020 regulation case records 12 s.

| Case | Launch file | Guide |
| --- | --- | --- |
| FIC1 | `cartesian-fic1-sphere.launch.py` | [Tracking and contact](docs/reports/sphere-tool.md) |
| FIC1 with direct force feedback | `cartesian-fic1-sphere-force-feedback.launch.py` | [Paired experiment](docs/reports/ac1e2-iac1e2-comparison.md) |
| FIC2A3 | `cartesian-fic2a3-sphere.launch.py` | [Intrinsic position and pitch](docs/reports/fic2a3-fr3-20deg.md) |
| IAC1 | `cartesian-iac1-sphere.launch.py` | [Normal estimation at −20°](docs/reports/iac1-fr3-20deg.md) |
| AC2E2 | `cartesian-ac2e2-sphere.launch.py` | [Intrinsic reference and projected motion-error update](docs/reports/ac2e2-fr3.md) |
| IAC2E2 | `cartesian-iac2e2-sphere.launch.py` | [Intrinsic reference and momentum correction](docs/reports/iac2e2-fr3.md) |
| FIC2 | `cartesian-fic2-sphere.launch.py` | [Full-information reference and paired results](docs/reports/ac2e2-iac2e2-comparison.md) |
| AC1E2 | `cartesian-ac1e2-sphere.launch.py` | [Tracking at 0° and −20°](docs/reports/ac1e2-fr3.md) |
| IAC1E2 tracking | `cartesian-iac1e2-sphere.launch.py` | [Tracking at 0° and −20°](docs/reports/iac1e2-fr3-20deg.md) |
| IAC1E2 exp020 stationary force regulation | `cartesian-iac1e2-exp020-regulation.launch.py` | [Force regulation](docs/reports/iac1e2-exp020-regulation.md) · [Friction and disturbance](docs/reports/iac1e2-exp020-friction.md) |
| Standard tool preview | `sphere_preview.launch.py` | [Inspect the sphere and stem](docs/reports/sphere-tool.md#running-and-output) |
| exp020 scene preview and template | `fr3_exp020_template.launch.py` | [Model and template reuse](docs/reports/iac1-tracking-exp020-model.md) |
| gazebo-fr3-hfs scene template | `gazebo-fr3-hfs.launch.py` | [Official Franka Hand, 25 mm sphere, and dedicated HFS hardware](docs/models/gazebo-fr3-hfs.md) |
| gazebo-fr3-hfs joint effort | `gazebo-fr3-hfs.launch.py` | [Joint-2 tracking and sphere contact with the original 15 mm sphere](docs/reports/gazebo-fr3-hfs-joint-effort.md) |
| gazebo-fr3-hfs Cartesian force | `cartesian-force-hfs.launch.py` | [Run 12 starting pose, 2 N baseline and 10 N comparison](docs/reports/gazebo-fr3-hfs-cartesian-force.md) |
| FR3 HFS vertical Cartesian force | `cartesian-force-hfs.launch.py wrist:=vertical` | [Matched 2 N and 10 N wrist comparisons](docs/reports/gazebo-fr3-hfs-vertical.md) |
| FR3 HFS Cartesian hybrid | `cartesian-hybrid-hfs.launch.py` | [X trajectory and Z force tracking](docs/reports/gazebo-fr3-hfs-cartesian-hybrid.md) · [Run 04 comparison at three friction coefficients](docs/reports/gazebo-fr3-hfs-hybrid-run04-friction.md) |
| FR3 HFS IAC1E2 | `cartesian-hybrid-iac1-hfs.launch.py` | [Sphere-center tracking, force feedback, and friction compensation from the baseline or vertically aligned pose](docs/reports/gazebo-fr3-hfs-iac1e2.md) |
| FR3 HFS force-estimate sensitivity | `gazebo_fr3_hfs_force_error_run.py` | [Run 04-derived bias, drift, and fluctuation in force control and IAC1E2](docs/reports/gazebo-fr3-hfs-force-estimate-sensitivity.md) |

## Simulation results

AC2E2 and IAC2E2 use the same FIC2 preparation and force loop. The 15° and 100 mm tracking case records 16 s. [Paired Gazebo results](docs/reports/ac2e2-iac2e2-comparison.md)

The default 50 µs regression passed for FIC2, AC2E2 and IAC2E2, and for nominal and disturbed exp020 regulation. [Regression outputs](results/controller_compliance_50us/)

The case guides link to run data, acceptance checks, plots and replays. The comparative reports provide the numerical results and acceptance thresholds for each reference model. [Paired AC1E2 and IAC1E2 results](docs/reports/ac1e2-iac1e2-comparison.md) · [IAC1E2 Gazebo and planar MATLAB ODE](docs/reports/iac1e2-gazebo-matlab.md)

## Documentation

- [Controller configuration and development](docs/controllers.md)
- [FIC1 offline hardware configuration](docs/fic1-offline-hardware.md)
- [MATLAB workspace](../hmfc/README.md)
- [Archived two-axis benchmark](docs/reports/fic1-fr3-20deg.md) · [Archived baseline interfaces](docs/reports/INTERFACES.md)

The verified environment uses Ubuntu 24.04.5 LTS, ROS 2 Jazzy and Gazebo Harmonic 8.15.0. The pinned builds use franka_ros2 3.6.1, franka_description 2.9.0, libfranka 0.20.5, ros2_control 4.50.0 and gz_ros2_control 1.2.20. [Source revisions](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos) · [Package versions](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/key-packages.txt) · [APT dependencies](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/required-apt-packages.txt)

To retrieve archived data and evidence in a fresh checkout, use the pinned snapshot.

```bash
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results evidence patches
```
