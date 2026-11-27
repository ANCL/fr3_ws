# gazebo-fr3-hfs scene template

[English](gazebo-fr3-hfs.md) | [简体中文](zh-cn/gazebo-fr3-hfs.md)

`gazebo-fr3-hfs` is a reusable FR3 spherical-tool contact scene in `fr3_hmfc`. It has its own tool, table, initial pose, controller configuration, and analytic contact parameters.

## Quick start

Run from the root of the built workspace. Gazebo opens with the arm at the initial pose and continues running until you close the window or press Ctrl+C. [Launch file](../../src/fr3_hmfc/launch/gazebo-fr3-hfs.launch.py)

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=true output_dir:="$PWD/results/gazebo-fr3-hfs"
```

The default output directory is `results/gazebo-fr3-hfs/` relative to the launch working directory. It contains the generated `fr3_hfs.urdf`, `fr3_hfs.world.sdf`, and `fr3_hfs_controllers.yaml`. Set `gui:=false` for headless operation:

```bash
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=false contact_backend:=analytic \
  output_dir:="$PWD/results/gazebo-fr3-hfs-analytic"
```

## Model and contact

| Item | Default |
| --- | --- |
| Robot and initial pose | Official seven-joint FR3 with Franka Hand. The base is fixed at the world origin. The fingers are fixed **12 mm** out from their closed positions on each side. The HFS JSON specifies the seven starting angles from a hardware log. |
| Tool | The cylindrical shaft is attached at the outer housing plane, **66 mm** along flange +Z. The outer plane to the farthest point of the fixed **25 mm** sphere measures **125 mm**. The shaft has an **8 mm** radius. The modeled hand and tool weigh **0.759 kg** using the original nominal shaft and sphere densities. |
| Table | The horizontal surface sits at world Z **217 mm**. Its modeled footprint is **0.50 m × 0.45 m**. |
| Tool frames | `fr3_hfs_tool_mount` is at the outer housing plane. `fr3_hfs_software_ee` and `fr3_hfs_sphere_center` lie along flange +Z at approximately **103 mm** and **179 mm**, respectively. |
| Timing | The Gazebo physics step is **50 µs**. The default controller-manager configuration is **5 kHz** (period **0.2 ms**). |

The default `native` backend uses Gazebo collision contact with the friction fields in the table SDF set to zero. The `analytic` backend applies the spherical-tool contact law through `Fic1Contact`, replacing the sphere collision while retaining the other collision shapes. The analytic scene loads the dedicated `fr3_hmfc/HfsHardware` plugin, which uses the combined mass, center of mass, and inertia tensor of the fixed assembly. The launch generates `fr3_hfs_bare_model.urdf` for the contact plugin and writes `contact.csv` with simulation time, ball-center kinematics, and normal contact force. The default pose leaves the sphere clear of the table, so the force trace starts at zero. [Contact plugin](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## ROS 2 interfaces and control

Gazebo spawns the robot before the controller manager activates the selected controllers. Both backends provide seven joint effort commands and position, velocity, and effort states. The default launch activates `joint_state_broadcaster` and holds the starting pose. Read joint states from `/joint_states` and the tool frames through TF. The Gazebo bridge publishes simulation time on `/clock`. The analytic backend also exposes `fr3/robot_time`, `fr3/robot_model`, and `fr3/robot_state` through ros2_control. Its `fr3_tcp` force and torque states follow the Franka robot-on-environment convention in the stiffness frame. The wrench fields in `fr3/robot_state` express the environment-on-robot reaction. [HFS hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [Scene assembly](../../src/fr3_hmfc/fr3_hmfc/gazebo_scene.py)

## Edit and build

Edit the HFS copies under `src/fr3_hmfc/config/gazebo-fr3-hfs/`:

| File | What to edit |
| --- | --- |
| [Tool Xacro](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.urdf.xacro) | Housing mounting plane, overall tool length, sphere radius, inertias, and software EE. |
| [HFS launch](../../src/fr3_hmfc/launch/gazebo-fr3-hfs.launch.py) | Fixed finger extension from the closed position on each side. |
| [World SDF](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) | Table pose and visual and collision dimensions. The analytic backend takes the plane height from the table pose and collision box. Use a horizontal table with this backend. |
| [Initial-state JSON](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) | Seven `q_initial_rad` angles in joint order, in radians. |
| [Controller YAML](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_controllers.yaml) | Update rate and controller types under `controller_manager.ros__parameters`. |
| [Contact YAML](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) | Normal stiffness, damping, and tangential stiffness for analytic contact. |

Relaunch after editing the configuration. For a new installation, build the workspace using its ROS 2 Jazzy and Gazebo Harmonic setup. The project README lists the verified dependency versions. [Build instructions](../../README.md#quick-start)

| Launch arguments | Usage |
| --- | --- |
| `initial_state_file` | Use another initial-state JSON. |
| `controller_config`, `controllers` | Supply a controller YAML and a space-separated list of controllers to activate. |
| `contact_backend` | Select `native` or `analytic`. |
| `preload`, `friction_mu`, `tangent_disturbance` | Analytic-contact settings, all zero by default. For nonzero preload, use an initial pose with the corresponding sphere penetration. |
| `gui`, `physics_step`, `output_dir` | Set GUI visibility, the physics step in seconds, and the output directory. |

## Validation

The native scene opened in Gazebo and published all seven joint states. The analytic backend started headlessly and recorded zero normal force at the starting pose. The default model check verifies the fixed fingers, tool dimensions and transforms, Gazebo sphere collision, and initial clearances. The sphere sits **2.05 mm** above the table, with at least **3.98 mm** lateral clearance between the shaft and each finger collision shape. The script writes `model_validation.json` in the run directory. [Model check script](../../scripts/gazebo_fr3_hfs_model_check.py)

```bash
python3 scripts/gazebo_fr3_hfs_model_check.py results/gazebo-fr3-hfs
```
