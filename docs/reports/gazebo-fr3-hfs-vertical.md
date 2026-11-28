# FR3 HFS vertical Cartesian force control

[English](gazebo-fr3-hfs-vertical.md) | [简体中文](zh-cn/gazebo-fr3-hfs-vertical.md)

This Gazebo experiment compares vertical wrist tracking with the original HFS joint hold. Both controllers regulate base-frame Z force through joints 2 and 4. The angle $\theta$ measures the tool shaft's deviation from the downward normal to the horizontal table.

## Quick start

From a built workspace, start the 2 N vertical controller and leave Gazebo open after the force sequence ends.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py wrist:=vertical gui:=true \
  output_dir:="$PWD/results/hfs-force-vertical-gui"
```

The robot starts above the table, tares the force estimate, and then ramps the compressive force. Joints 5 and 6 follow the vertical shaft reference during force control. Add `case:=run12` for 10 N. Use `wrist:=aligned-hold` for the matched original controller or omit the wrist option for the original HFS pose and controller. [Launch entry](../../src/fr3_hmfc/launch/cartesian-force-hfs.launch.py)

## Model and contact

| Item | Implementation |
| --- | --- |
| Environment | ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Pinocchio 4.1.0. The physics step is 50 µs and the controller period is 200 µs. |
| Robot and tool | Seven-joint FR3 with the official Franka Hand, fixed fingers, and a 25 mm sphere on a rigid shaft along flange +Z. The software end-effector origin is about 103 mm from the flange. |
| Matched initial state | The five non-wrist angles come from the Run 12 HFS pose. Joints 5 and 6 start at 0.00178 and 2.14 rad. The table surface is at 210 mm and the measured initial clearance rounds to 0.100 mm. |
| Contact | At penetration $\delta>0$, the analytic model applies $F_n=\max(0,k\delta-cv_z)$ upwards at the sphere center. Stiffness is $10^6$ N/m, damping is $10^3$ N·s/m, and tangential friction is zero. |

[HFS model](../models/gazebo-fr3-hfs.md) · [Aligned initial state](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_vertical_initial.json) · [Contact configuration](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

## Interfaces and control

The Gazebo port loads `fr3_contact_controller/CartesianForceVerticalController`. It evaluates the same wrist geometry as the libfranka variant using Pinocchio joint axes and the flange pose. Joint 5 turns the joint 6 axis into the horizontal plane, then joint 6 aligns the shaft with base $-Z$. The desired wrist rates cancel horizontal angular velocity from joints 1 through 4. The existing wrist PD gains track these two position and velocity references. Joint 7 retains its hold reference, and the force controller retains its taring, force scheduling, torque limits, and 20 mm workspace guard. [ROS 2 controller](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| Interface | Role |
| --- | --- |
| `/cartesian_force_controller/force_tracking` | Force reference $F_\mathrm{ref}$, tared estimate $\hat F$, compression command, software end-effector X and Z, state, and seven effort commands before backend gravity compensation. The configured telemetry period is 20 ms. |
| `/joint_states` | Gazebo joint position, velocity, and effort for all seven joints. Shaft tilt is reconstructed from these positions and the generated URDF. |
| `contact.csv` | Independent analytic sphere reaction $F_n$, sample-window peak, center velocity, and clearance. HFS hardware estimates the feedback force from the dynamics residual with a 5 Hz filter. |

[HFS sim hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [Original HFS force controller and signals](gazebo-fr3-hfs-cartesian-force.md)

## Build and record

Use `./scripts/build.sh` to build a fresh workspace, or rebuild `fr3_contact_controller` and `fr3_hmfc` after editing the controller or launch setup. Both modes use the same PI gains of 0.2 and 0.5. The 2 N case uses two-second rise, plateau and unload segments. The 10 N case uses 0.10 s rise and unload with a scheduled 5.80 s plateau. Configuration changes take effect on launch.

For a recorded run, launch in a fresh output directory. This example records the 2 N vertical case.

```bash
out="$PWD/results/hfs-force-vertical-repeat/default-vertical"
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py wrist:=vertical \
  gui:=false auto_activate:=false output_dir:="$out"
```

In another terminal, source the same simulation environment, set the same `out`, and start recording. Activate the controller after the recorder subscribes.

```bash
ros2 run controller_manager spawner cartesian_force_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_force_controller/force_tracking
# Run from another terminal after the recorder subscribes.
ros2 control set_controller_state cartesian_force_controller active
```

After the terminal phase and zero effort, record at least another 0.4 s of simulation time. Save `ros2 control list_controllers` and `ros2 control list_hardware_interfaces` to `list_controllers.txt` and `list_hardware_interfaces.txt` in the run directory. Stop the bag, then stop Gazebo to flush the contact log. For analysis, store the runs as `<case>-aligned-hold` and `<case>-vertical` under the same directory.

```bash
python3 scripts/gazebo_fr3_hfs_vertical_report.py results/hfs-force-vertical default
python3 scripts/gazebo_fr3_hfs_vertical_report.py results/hfs-force-vertical run12
```

[2 N settings](../../src/fr3_hmfc/config/cartesian-force-hfs.yaml) · [10 N overrides](../../src/fr3_hmfc/config/cartesian-force-hfs-run12.yaml) · [Analysis and plots](../../scripts/gazebo_fr3_hfs_vertical_report.py)

## Verification and results

Four headless runs reached `complete` and their final torque commands reached zero. Each matched pair used the same initial joints, table height, PI settings and force schedule. Peak tilt covers controller activation through its terminal phase. Tilt RMS covers the force-control phase, and force RMSE uses the sampled constant-reference plateau.

| Target | Controller | Peak tilt | Tilt RMS | Plateau feedback RMSE | Plateau reaction RMSE | Sampled plateau |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 2 N | Aligned hold | 0.0428° | 0.0332° | 0.00829 N | 0.00821 N | 1.98 s |
| 2 N | Vertical | 0.0678° | 0.0542° | 0.00823 N | 0.00814 N | 1.98 s |
| 10 N | Aligned hold | 0.382° | 0.295° | 0.316 N | 0.0579 N | 5.77 s |
| 10 N | Vertical | 0.342° | 0.333° | 0.318 N | 0.0552 N | 5.78 s |

At 2 N, vertical tracking increased both tilt measures relative to the aligned hold. At 10 N, it reduced peak tilt by about 10.3% while increasing tilt RMS. The 10 N vertical trace levels off near 0.342°, while the aligned hold trace rises gradually and exceeds it near the end of the plateau. Feedback force RMSE was close for the two modes at each target.

The vertical controller commanded a mean joint-6 effort of −0.177 N·m at 2 N and −0.896 N·m at 10 N over the last second of each plateau. The corresponding proportional deflections $|u_6|/150$ are about 0.0677° and 0.342°, consistent with the residual tilt under load. The vertical runs had maximum software end-effector X excursions of 0.222 mm and 5.27 mm, respectively. All four runs cleared the stem and stayed inside the workspace guard. These results use a horizontal, frictionless analytic contact model.

![10 N shaft tilt and wrist positions](../../results/hfs-force-vertical/run12-comparison/orientation.png)

### Run 12 hardware comparison with the 20 mm workspace limit

The FR3 curves use the original Run 12 hardware recording. The HFS curves show the 10 N vertical-controller simulation. Time starts when each controller enters force control, and X displacement is relative to each run's first controller sample. The second figure shows the first 0.200 s, including initial contact, the simulated sphere gap, and vertical velocities.

![Run 12 hardware and vertical-controller force tracking, compression command, and X displacement](../figures/gazebo-fr3-hfs-vertical/run12_comparison.png)

![Run 12 hardware and vertical-controller first contact, simulated sphere gap, and vertical velocities](../figures/gazebo-fr3-hfs-vertical/run12_impact.png)

[Comparison PDF](../figures/gazebo-fr3-hfs-vertical/run12_comparison.pdf) · [First contact PDF](../figures/gazebo-fr3-hfs-vertical/run12_impact.pdf) · [Metrics](../../results/hfs-force-vertical/run12-vertical/run12_comparison.json) · [Comparison script](../../scripts/gazebo_fr3_hfs_run12_comparison.py)

## Curves and data

| Force target | Comparison plots | Vertical controller plots and raw data |
| --- | --- | --- |
| 2 N | [Tilt and wrist positions](../../results/hfs-force-vertical/default-comparison/orientation.pdf) · [Position and velocity](../../results/hfs-force-vertical/default-comparison/position-velocity.pdf) · [Metrics](../../results/hfs-force-vertical/default-comparison/comparison.json) | [Force and compression command](../../results/hfs-force-vertical/default-vertical/figures/force.pdf) · [Seven joint positions and velocities](../../results/hfs-force-vertical/default-vertical/figures/motion.pdf) · [Joint effort](../../results/hfs-force-vertical/default-vertical/figures/effort.pdf) · [Bag and CSVs](../../results/hfs-force-vertical/default-vertical/) |
| 10 N | [Tilt and wrist positions](../../results/hfs-force-vertical/run12-comparison/orientation.pdf) · [Position and velocity](../../results/hfs-force-vertical/run12-comparison/position-velocity.pdf) · [Metrics](../../results/hfs-force-vertical/run12-comparison/comparison.json) | [Force and compression command](../../results/hfs-force-vertical/run12-vertical/figures/force.pdf) · [Seven joint positions and velocities](../../results/hfs-force-vertical/run12-vertical/figures/motion.pdf) · [Joint effort](../../results/hfs-force-vertical/run12-vertical/figures/effort.pdf) · [Bag and CSVs](../../results/hfs-force-vertical/run12-vertical/) |

[2 N aligned-hold data](../../results/hfs-force-vertical/default-aligned-hold/) · [10 N aligned-hold data](../../results/hfs-force-vertical/run12-aligned-hold/)
