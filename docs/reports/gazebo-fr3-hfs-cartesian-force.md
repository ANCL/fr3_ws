# Cartesian force control in gazebo-fr3-hfs

[English](gazebo-fr3-hfs-cartesian-force.md) | [简体中文](zh-cn/gazebo-fr3-hfs-cartesian-force.md)

The ROS 2 Cartesian force controller reached the table and entered force regulation in the HFS scene. In the original run, the sphere rebounded after impact and the controller terminated at 0.576 s when the estimated force fell below 0.5 N. All seven effort commands ramped down to zero. This run covered approach, impact, and contact-loss termination. The 2 N hold and planned unload were beyond the termination point.

## Quick start

Run in the built workspace. Gazebo starts the experiment automatically and keeps the window open after the controller reaches its terminal phase. Close Gazebo or press Ctrl+C to end the simulation.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-force-gui"
```

[Launch file](../../src/fr3_hmfc/launch/cartesian-force-hfs.launch.py) · [Controller settings](../../src/fr3_hmfc/config/cartesian-force-hfs.yaml)

## Model and contact

| Item | Simulation setting |
| --- | --- |
| Runtime | ROS 2 Jazzy, Gazebo Harmonic 8.15.0, and Pinocchio 4.1.0. |
| Robot and tool | Seven-axis FR3, official Franka Hand with fixed fingers, and a rigid spherical tip of diameter 25 mm. The software end effector is 103 mm along flange +Z, and the sphere center is 179 mm along the same axis. |
| Table and initial state | Horizontal table at world $z=217$ mm. The sphere starts with approximately 2.05 mm clearance and zero preload. |
| Contact law | With penetration $\delta>0$, Gazebo applies an upward normal reaction $F_n=\max(0,k\delta-cv_z)$ through the sphere center. The stiffness is $10^6$ N/m and the damping is $10^3$ N·s/m. The tangential disturbance and friction coefficient are zero. |
| Timing | Gazebo physics step of 50 µs, controller manager configured at 1 kHz, contact CSV logged at about 1 kHz, and controller telemetry recorded at a median interval of 20 ms. |

[HFS model and initial pose](../models/gazebo-fr3-hfs.md) · [Analytic contact parameters](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) · [Contact system](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## Interfaces and control

The experiment loads `fr3_joint_controller/CartesianForceController` from the `contact-control-franka-ros2` submodule. The controller tares its feedback for 250 ms. It then starts the 6 s reference schedule with a 2 s rise, a 2 s hold at 2 N, and a 2 s unload. Contact confirmation requires the estimated force to remain at or above 0.5 N for 30 ms. The compression command combines reference feedforward with proportional and integral gains of 0.2 and 0.5. Integration starts after contact confirmation. The command is mapped to joint 2 and 4 efforts through the end-effector Z Jacobian. The other five joints hold their captured angles with joint PD. [Controller source](../../src/fr3_joint_controller/src/cartesian_force_control.cpp)

The HFS launch selects `fr3_hmfc/HfsHardware`. Its dynamics and gravity compensation include the fixed assembly. Its residual-based wrench estimate uses a 5 Hz filter. The `fr3_tcp` export converts that estimate to Franka’s robot-on-environment sign convention in stiffness frame axes. The controller transforms it to the base frame, reverses the Z sign, and subtracts its tare offset to obtain positive compression $\hat F$. The analytic reaction $F_n$ is logged separately at the sphere and provides a direct comparison with the filtered estimate. [HFS hardware backend](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

| Signal | Data |
| --- | --- |
| `fr3_joint1` through `fr3_joint7` | Position and velocity states and seven claimed effort command interfaces. |
| `fr3_tcp/force.x`, `force.y`, `force.z` | Force estimated in the stiffness frame. |
| `/cartesian_force_controller/force_tracking` | Phase, force reference, estimated force, compression command, end-effector X and Z, and seven effort commands $u_i$ before backend gravity compensation. |
| `/joint_states` | Seven joint positions, velocities, and projected Gazebo joint effort states $\tau_i$. |
| `/clock`, `contact.csv` | Simulation time, sphere-center position and velocity, and analytic contact reaction, including the maximum over each logging interval. |

## Build and record

Before the first run, initialize the submodules using `git submodule update --init --recursive` and build with `./scripts/build.sh`. The launch reads the HFS initial pose for both spawning and the controller's startup check, then writes the resolved ROS parameters and generated model into the output directory. A parameter change takes effect on relaunch. Use a fresh output directory for each recording.

Start a headless recording run in one terminal.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=false auto_activate:=false output_dir:="$out"
```

Load the controller inactive in a second terminal and start the recorder. Wait for the recorder to subscribe to both topics.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 run controller_manager spawner cartesian_force_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_force_controller/force_tracking
```

Activate the experiment in a third terminal. After the terminal phase and torque ramp-down, record at least 0.4 s of additional simulation time. Stop the bag recorder, then stop Gazebo to close the CSV. Run the report script against the recording directory.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 control set_controller_state cartesian_force_controller active
# After termination and ramp-down, before closing Gazebo:
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
# After stopping the recorder and Gazebo:
python3 scripts/gazebo_fr3_hfs_cartesian_force_report.py "$out"
```

[Analysis and plotting script](../../scripts/gazebo_fr3_hfs_cartesian_force_report.py)

## Validation and results

The rerun from `cartesian-force-hfs.launch.py` confirmed that the generated URDF loads `fr3_hmfc/HfsHardware`. The force estimate was near zero during tare and positive after contact. First contact occurred at 0.518 s, the analytic reaction peaked at 25.1 N, and `contact_lost` terminated the run at 0.578 s. All seven effort commands ramped down to zero. The figures below show the original run. [Rerun validation](../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/validation.json) · [Rerun force plot](../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/figures/force.pdf)

The controller manager reported the plugin active, the seven effort command interfaces claimed, and the three TCP force interfaces available. Before correcting the TCP convention, an earlier run reached the table but timed out at 4 s with `no_contact`. The last controller force estimate was −2.86 N while the sampled analytic reaction at termination was +0.855 N. After correcting the convention, the phase sequence was `taring → seeking_contact → regulating → contact_lost`. [Before correction](../../results/gazebo-fr3-hfs-cartesian-force-trial/validation.json) · [After correction](../../results/gazebo-fr3-hfs-cartesian-force/validation.json)

| Measurement with corrected TCP convention | Result |
| --- | ---: |
| First and last nonzero contact intervals before termination | 0.518 s and 0.523 s |
| First recorded regulation sample | 0.552 s |
| Termination time | 0.576 s |
| Estimated force and analytic reaction at termination | 0.494 N and 0 N |
| Peak analytic contact reaction | 23.7 N |
| Maximum sphere penetration | 20.6 µm |
| Peak downward sphere speed before termination | 15.8 mm/s |
| Peak absolute effort command for joints 2 and 4 | 0.216 N·m and 0.182 N·m |
| Joint 7 peak speed before termination | 1.38 rad/s |
| Final controller effort commands | 0 N·m on all axes |

Times are relative to the end of taring. The script aligns the headerless controller telemetry using the bag’s simulation timestamps and the running elapsed-time field. The largest alignment residual during the approach and regulation was 0.300 ms. The force limit is evaluated on the filtered estimate. The 23.7 N peak is from the analytic contact log and occurs during the initial impact. The contact intervals ended before the estimate completed the 30 ms contact confirmation, consistent with the estimator’s filter delay. After terminal effort reaches zero, joint 7 continues drifting in the analytic scene.

A separate run lowered the contact-loss threshold to 0.1 N. The sphere separated after the first impact at about 0.524 s. The lower threshold delayed termination to 0.633 s, and the run again ended with `contact_lost` and zero commanded efforts. The contact-confirmation threshold was 0.5 N in both runs. [Threshold override](../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/threshold_override.yaml) · [Threshold run results](../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/validation.json)

The GUI launch also opened a Gazebo window, automatically activated both controllers, and published force telemetry. [GUI launch log](../../results/gazebo-fr3-hfs-cartesian-force-gui-smoke/launch.log)

[Validation JSON](../../results/gazebo-fr3-hfs-cartesian-force/validation.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force/bag/metadata.yaml) · [Force telemetry](../../results/gazebo-fr3-hfs-cartesian-force/force_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-force/joint_states.csv) · [Analytic contact CSV](../../results/gazebo-fr3-hfs-cartesian-force/contact.csv) · [Launch log](../../results/gazebo-fr3-hfs-cartesian-force/launch.log)

## Figures

The force plot shows the reference, the live force estimate, the analytic contact peak per logging interval, the compression command, and the sphere clearance $g$. The force estimate is plotted while it updates. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/force.pdf)

![Force feedback, controller input and sphere clearance](../figures/gazebo-fr3-hfs-cartesian-force/force.png)

Joint positions are relative to their sampled values at the end of taring. The zero lines mark the approximate position hold and zero velocity references for the five PD joints. Joints 2 and 4 are force-controlled. The bottom panel shows sphere-center vertical velocity. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/motion.pdf)

![Joint position and velocity, and sphere vertical speed](../figures/gazebo-fr3-hfs-cartesian-force/motion.png)

The upper panel shows the seven controller commands before gravity compensation. The lower panel shows the Gazebo joint effort states. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/effort.pdf)

![Controller commands and Gazebo joint efforts](../figures/gazebo-fr3-hfs-cartesian-force/effort.png)
