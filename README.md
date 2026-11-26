# Franka FR3 — ROS 2 / Gazebo motion and force control

[English](README.md) | [简体中文](docs/zh-cn/README.md)

## Project overview

This workspace evaluates the [TCST26-1104 controllers](../hmfc/docs/TCST26-1104.md) on a spherical-tool FR3 using ROS 2 Jazzy, Gazebo Harmonic and the official Franka model. The experiments cover trajectory tracking, normal estimation, force feedback and stationary force regulation.

## Quick start

From the workspace root, initialize the pinned submodules, build and start the default FIC1 simulation.

If the workspace was built with libfranka 0.20.5, move the existing `build/` and `install/` directories aside before rebuilding with 0.18.2.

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

### Hardware compile check

After building the simulation, run the optional check from the workspace root. It builds the hardware executables under `build/contact-control-franka/` against the workspace installation of libfranka 0.18.2. Use the hardware project's own build instructions on the lab machine. [Hardware build instructions](https://github.com/zichen929/contact-control-franka/blob/main/README.md#build-and-run)

```bash
git submodule update --init -- src/contact-control-franka
./scripts/check_contact_control_franka_build.sh
```

## Project structure

| Path | Contents |
| --- | --- |
| [src/fr3_hmfc](src/fr3_hmfc/) | Controllers, Gazebo adapters and launch entries |
| [src/fr3_hmfc/config](src/fr3_hmfc/config/) | Case YAML, robot descriptions and scenes |
| [src/contact-control-franka](src/contact-control-franka) | Standalone FR3 hardware project |
| [config](config/) | Selected build packages |
| [scripts](scripts/) | Build, batch runs, validation and plotting |
| [docs/reports](docs/reports/) | Bilingual simulation guides and validation reports |
| [docs/figures](docs/figures/), [docs/handoff](docs/handoff/) | Figures and task history |
| `results/`, `evidence/` | Local run data and build or validation logs |

## Simulation guides

Run an entry with `ros2 launch fr3_hmfc <launch-file>` after sourcing the workspace. The default FIC2, AC2E2 and IAC2E2 cases record 8 s. The other standard tracking cases record 36 s. Exp020 regulation records 12 s, and exp020 shared tracking records the approach plus 12 s after contact confirmation.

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
| IAC1E2 exp020 shared tracking | `cartesian-iac1e2-exp020-tracking.launch.py` | [Controller from contact-control-franka](docs/reports/iac1e2-exp020-tracking.md) |
| Standard tool preview | `sphere_preview.launch.py` | [Inspect the sphere and stem](docs/reports/sphere-tool.md#running-and-output) |
| exp020 scene preview and template | `fr3_exp020_template.launch.py` | [Model and template reuse](docs/reports/iac1-tracking-exp020-model.md) |

## Simulation results

AC2E2 and IAC2E2 use the same FIC2 preparation and force loop. The 15° and 100 mm tracking case records 16 s. [Paired Gazebo results](docs/reports/ac2e2-iac2e2-comparison.md)

The default 50 µs regression passed for FIC2, AC2E2 and IAC2E2, for nominal and disturbed exp020 regulation, and for exp020 tracking with stationary and 10 mm X references. [Regression outputs](results/controller_compliance_50us/)

The case guides link to run data, acceptance checks, plots and replays. The comparative reports provide the numerical results and acceptance thresholds for each reference model. [Paired AC1E2 and IAC1E2 results](docs/reports/ac1e2-iac1e2-comparison.md) · [IAC1E2 Gazebo and planar MATLAB ODE](docs/reports/iac1e2-gazebo-matlab.md)

With libfranka 0.18.2, the 36 s FIC1 and IAC1E2 spherical-tool runs passed the existing Gazebo acceptance checks at a 50 µs physics step. IAC1E2 also passed the comparison with the existing MATLAB ODE reference.

## Documentation

- [Controller configuration and development](docs/controllers.md)
- [FIC1 offline hardware configuration](docs/fic1-offline-hardware.md)
- [MATLAB workspace](../hmfc/README.md)
- [Archived two-axis benchmark](docs/reports/fic1-fr3-20deg.md) · [Archived baseline interfaces](docs/reports/INTERFACES.md)

The workspace uses Ubuntu 24.04.5 LTS, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, franka_ros2 3.6.1, franka_description 2.9.0, libfranka 0.18.2, ros2_control 4.50.0 and gz_ros2_control 1.2.20. `scripts/build.sh` applies a compatibility patch to a generated copy of franka_ros2 to retain the Gazebo robot model and state interfaces with libfranka 0.18.2. In this build, the ROS 2 hardware point-to-point action returns an error before starting motion because libfranka 0.18.2 cannot use the state cached by ros2_control for action feedback. [Build script](scripts/build.sh) · [Compatibility patch](config/franka_ros2-libfranka-0.18.2.patch)

The archived snapshot contains the original libfranka 0.20.5 deployment evidence. [Source revisions](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos) · [Package versions](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/key-packages.txt) · [APT dependencies](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/required-apt-packages.txt)

```bash
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results evidence patches
```
