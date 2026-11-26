# Cartesian controller development

[English](controllers.md) | [简体中文](zh-cn/controllers.md)

Run a case from the workspace root. For example, start spherical-tool IAC1E2 in Gazebo and leave the window open after recording.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1e2_gui"
```

## Cases and configuration

Each case has a `cartesian-<controller>-<case>.launch.py` entry in [launch](../src/fr3_hmfc/launch/) and a YAML file with the same stem in [config](../src/fr3_hmfc/config/). See the [simulation catalog](../README.md#simulation-guides) for the available entries.

- `controller` contains ROS parameters for gains, references, startup, adaptation, and limits. Use a decimal point for floating-point values such as `25.0`. AC1E2 derives its adaptation pole from the motion gains and requires real motion poles.
- `scene` contains the physics step, initial pose, and contact parameters. List the seven values of `q_initial_rad` in joint order. The standard sphere scene uses this pose to initialize the inverse kinematics for joints 2 and 4. Tool geometry remains in Xacro and the exp020 table geometry remains in SDF.
- `launch` holds launch defaults such as `gui` and `output_dir`. Use `--show-args` to see the available command-line overrides. Launch writes the resolved `*_controllers.yaml` into the run directory with the URDF and simulation output.

The spherical-tool cases read common defaults from `cartesian-fic1-contact.yaml` and apply overrides from the selected case YAML. Both exp020 cases have independent YAML profiles and use the same scene template. Edit the case YAML and relaunch to change its defaults. Use `cartesian-fic1-hardware.launch.py` to generate the offline hardware configuration. [exp020 regulation profile](../src/fr3_hmfc/config/cartesian-iac1e2-exp020-regulation.yaml) · [exp020 tracking profile](../src/fr3_hmfc/config/cartesian-iac1e2-exp020-tracking.yaml) · [Offline configuration](fic1-offline-hardware.md)

## Reuse controllers

- **One ROS 2 plugin, multiple control modes.** AC2E2, IAC2E2 and FIC2 select their control law with `controller.intrinsic_mode`. They share `fr3_hmfc/Fic1Controller`, its plugin description and the spherical-tool contact backend. Each mode has a matching launch and YAML pair. The shared source and plugin description use the plugin's own stem. [Shared controller](../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp)
- **One control library for Gazebo and hardware.** Exp020 tracking uses the ROS 2 adapter and `contact_control_core` from `contact-control-franka`. Keep the adapter source in that repository and register its plugin description under the case stem in `fr3_hmfc`. The case YAML supplies the ROS trial inputs, scene and launch defaults. Its `controller.tracking_config` selects the shared `.conf` for gains, trajectory timing and limits. The launch snapshots the selected file and passes the snapshot path through the resolved ROS parameters. [CMake registration](../src/fr3_hmfc/CMakeLists.txt) · [Tracking guide](reports/iac1e2-exp020-tracking.md)

## Add a case or controller

1. When reusing a plugin, copy the closest YAML and launch entry. Give them the same new stem and let the YAML select the control mode or case overrides.
2. For a new, dedicated plugin in `fr3_hmfc`, use the case stem with `-controller.cpp` and `-controller-plugins.xml`. Register the plugin and install its target in CMake. Select the plugin in the launch setup and pass the case's `controller` parameters via `write_controller_config`. Choose the scene and contact backend that match the task.
3. Declare ROS parameters in `on_init`. Load and validate them in `on_configure`, then bind the interfaces and initialize the starting reference from the measured state in `on_activate`. Use the cached parameters and synchronized robot state in `update`. Release semantic state bindings in `on_deactivate` and let controller manager release the loaned interfaces on deactivation.
4. Build `fr3_hmfc`, check the launch arguments, then run Gazebo to completion in a fresh output directory. Inspect the resolved parameters, measured state, effort commands, and completion marker. Record the run command and acceptance criteria in the bilingual guide for the case.

[Runtime parameter helpers](../src/fr3_hmfc/include/fr3_hmfc/controller_parameters.hpp) · [CMake registration](../src/fr3_hmfc/CMakeLists.txt) · [Reusable exp020 scene](reports/iac1-tracking-exp020-model.md)
