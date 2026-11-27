# Joint-effort control in gazebo-fr3-hfs

[English](gazebo-fr3-hfs-joint-effort.md) | [简体中文](zh-cn/gazebo-fr3-hfs-joint-effort.md)

The headless run used the original HFS geometry with a 15 mm sphere and a 165 mm table. It activated `JointEffortController` and recorded 8.62 s of simulated motion. Joint 2 reached 1.23° of the 2° reference excursion. The sphere touched the table during the sweep and the normal reaction peaked at 10.3 N. [Current HFS geometry](../models/gazebo-fr3-hfs.md)

## Quick start

From the built workspace root, run the joint-effort controller with the currently installed HFS scene. The joint-2 reference returns to its starting value after 6 s of simulation. Gazebo stays open and the controller continues holding the activation pose.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-joint-effort-gui"
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=true contact_backend:=analytic \
  controller_config:="$PWD/src/fr3_hmfc/config/gazebo-fr3-hfs/joint_effort_controller.yaml" \
  controllers:="joint_state_broadcaster joint_effort_controller" output_dir:="$out"
```

[HFS scene](../models/gazebo-fr3-hfs.md) · [Controller YAML](../../src/fr3_hmfc/config/gazebo-fr3-hfs/joint_effort_controller.yaml)

## Model and contact

The case uses ROS 2 Jazzy, Gazebo Harmonic 8.15.0, and Pinocchio 4.1.0. It uses the HFS model with seven revolute joints, a fixed spherical tip of radius 7.5 mm, and a horizontal table at $z=165$ mm in the world frame. The sphere starts 2.14 mm above the table with zero preload. The run uses the scene's analytic contact option with zero friction coefficient and zero tangential disturbance. [HFS model and initial pose](../../src/fr3_hmfc/config/gazebo-fr3-hfs/) · [Contact parameters](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

The contact system computes penetration from the sphere's lowest point. During penetration it applies the upward force $F_n=\max(0,k\delta-cv_z)$, where $\delta$ is the penetration depth and $v_z$ is the sphere-center velocity along world $+Z$. The underlying Gazebo hardware interface computes gravity compensation from the loaded URDF, including the fixed tool assembly, and adds it to the joint-effort commands. [Contact system](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [Gazebo gravity compensation](../../src/franka_ros2/franka_gazebo/franka_gazebo_hardware/src/franka_gazebo_hardware_interface.cpp)

## Interfaces and control

The controller reads the seven joint positions and velocities and claims their seven effort command interfaces. It captures the current position on activation. Over the first 6 s the joint-2 reference is $q_{2,d}(t)=q_{2,0}+A\sin^4(\pi t/6)$ with $A=2^\circ$. The joint-2 acceleration command combines reference acceleration with position and velocity error using gains 10 and 2. Pinocchio inverse dynamics converts that command to joint effort with gravity set to zero in the controller model. The remaining six joints use position-hold feedback with gains 10 and 2. [Controller source](../../src/fr3_joint_controller/src/joint_effort_controller.cpp)

| Signal | Use |
| --- | --- |
| `/joint_effort_controller/joint2_tracking` | Joint-2 position reference, measured position and velocity, error, update period, and controller command $u_2$ before backend gravity compensation. The report reconstructs reference velocity from the published position reference and the trajectory formula. |
| `/joint_states` | All seven joint positions, velocities, and Gazebo effort states $\tau_i$. The effort state is the joint-transmitted torque projected onto the joint axis and includes the effect of gravity compensation and loading. |
| `/clock` and `contact.csv` | Simulation time and analytic contact reaction. Each contact row records the instantaneous reading and the extrema over its approximately 1 ms logging interval. |

## Build and record

Run `git submodule update --init --recursive` and `./scripts/build.sh` before the first run. The launch uses the existing HFS scene and a separate YAML to register the controller at 1 kHz. The physics step is 50 µs. The run measured a median control period of 1 ms and a median joint-2 telemetry interval of 20 ms. The trajectory amplitude and duration are defined in the controller source and take effect after rebuilding `fr3_joint_controller`.

To record a new result, pick a fresh output directory and start the recorder **before** launching Gazebo. Use the same `out` value in both terminals. Set `gui:=false` in the launch command for a headless run.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-joint-effort-repeat"
mkdir -p "$out"
ros2 bag record -s sqlite3 -o "$out/bag" \
  --topics /joint_states /joint_effort_controller/joint2_tracking /clock
```

For a recording run, set `controllers:=joint_state_broadcaster` in the launch command. Configure the joint-effort controller, then wait for the recorder to subscribe to `/joint_effort_controller/joint2_tracking` before activating it.

```bash
ros2 run controller_manager spawner joint_effort_controller --inactive
ros2 control set_controller_state joint_effort_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

After recording at least 8 s of simulation telemetry, stop the recorder and close Gazebo to flush the contact log. Run the report script with the workspace sourced.

```bash
python3 scripts/gazebo_fr3_hfs_joint_effort_report.py "$out"
```

[Report and plotting script](../../scripts/gazebo_fr3_hfs_joint_effort_report.py)

## Validation and results

The manager reported the controller as `active` and all seven effort interfaces as claimed. The recorded reference reached its 2° peak at 3 s and returned to its starting position after 6 s. The logs contained 431 controller telemetry messages, 8,621 joint-state records, and 8,620 contact records in the analyzed interval. The sampled joint-2 controller command stayed within its 2 N·m limit.

| Measurement | Result |
| --- | ---: |
| Joint-2 actual peak excursion | 1.23° |
| Joint-2 position RMSE over the 6 s maneuver | 0.375° |
| Joint-2 peak absolute position error | 0.770° |
| Joint-2 velocity RMSE over the 6 s maneuver | 0.379°/s |
| Joint-2 position RMSE after 7 s | 0.0114° |
| Peak absolute joint-2 controller command $u_2$ | 0.222 N·m |
| Peak absolute joint-2 Gazebo effort state $\tau_2$ | 31.2 N·m |
| Peak joint-4 excursion from the scene start pose | 1.15° |
| First and last intervals with a nonzero normal reaction | 1.29 s and 4.79 s |
| Peak normal reaction and final reaction | 10.3 N and 0 N |
| Minimum stem-to-table clearance | 7.03 mm |

The first contact coincided with a drop in joint-2 velocity. The contact interval covered the trajectory's 3 s reference peak. The normal force is a measured outcome of the simulation contact law. This joint controller has no force reference or force feedback.

[Validation JSON](../../results/gazebo-fr3-hfs-joint-effort/validation.json) · [Controller state](../../results/gazebo-fr3-hfs-joint-effort/list_controllers.txt) · [Claimed interfaces](../../results/gazebo-fr3-hfs-joint-effort/list_hardware_interfaces.txt) · [Launch log](../../results/gazebo-fr3-hfs-joint-effort/launch.log)

[ROS bag metadata](../../results/gazebo-fr3-hfs-joint-effort/bag/metadata.yaml) · [Joint-2 CSV](../../results/gazebo-fr3-hfs-joint-effort/joint2_tracking.csv) · [Joint states CSV](../../results/gazebo-fr3-hfs-joint-effort/joint_states.csv) · [Contact CSV](../../results/gazebo-fr3-hfs-joint-effort/contact.csv)

### Result plots

Joint-2 position and velocity tracking and controller output before gravity compensation. [PDF](../figures/gazebo-fr3-hfs-joint-effort/joint2_tracking.pdf)

![Joint-2 tracking and command](../figures/gazebo-fr3-hfs-joint-effort/joint2_tracking.png)

Seven-joint position changes, velocities, and Gazebo effort states. Joint 2 is referenced to its activation position. The other six position curves are referenced to the scene initial values. [PDF](../figures/gazebo-fr3-hfs-joint-effort/joint_responses.pdf)

![Joint positions, velocities, and effort states](../figures/gazebo-fr3-hfs-joint-effort/joint_responses.png)

Peak normal force per contact logging interval and signed sphere-to-table gap. A negative gap denotes penetration in the analytic contact model. [PDF](../figures/gazebo-fr3-hfs-joint-effort/sphere_contact.pdf)

![Normal force and sphere clearance](../figures/gazebo-fr3-hfs-joint-effort/sphere_contact.png)
