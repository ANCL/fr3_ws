# FR3 HFS Cartesian hybrid control

[English](gazebo-fr3-hfs-cartesian-hybrid.md) | [简体中文](zh-cn/gazebo-fr3-hfs-cartesian-hybrid.md)

The Cartesian hybrid controller moves the FR3 software end-effector 10 mm along base-frame X while applying up to 3 N of compression along base-frame −Z. The configuration uses the upstream `CartesianHybridController` with its default quintic trajectory and force schedule.

## Quick start

From the built workspace, start the controller and leave the Gazebo window open after the run.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-gui"
```

The tool starts above the table. The controller tares the unloaded estimate, ramps compression, moves along X, and unloads after the endpoint hold. Close the window or press Ctrl+C to stop Gazebo. Select `gui:=false` for a headless run. [Launch entry](../../src/fr3_hmfc/launch/cartesian-hybrid-hfs.launch.py)

## Model and contact

| Item | Implementation |
| --- | --- |
| Software | ROS 2 Jazzy, Gazebo Harmonic 8.15.0, and Pinocchio 4.1.0 |
| Robot and tool | Seven-joint FR3, Franka Hand with fixed fingers, and a rigid tool with a 25 mm sphere |
| Initial configuration | HFS Run 12 joint pose, horizontal table at approximately 214 mm, and no preload |
| Physics and control | 50 µs physics step and 5 kHz configured controller rate. The contact reaction is sampled every 1 ms and controller telemetry approximately every 20 ms of simulation time. |
| Contact | With penetration $\delta>0$, the sphere receives $F_n=\max(0,k\delta-cv_z)$ along base $+Z$. Here $k=10^6$ N/m and $c=10^3$ N·s/m. Friction and tangential disturbance are zero. |

The software end-effector is about 103 mm along flange +Z. The ball-centre trajectory follows the tool geometry and differs from that of the software end-effector. Force signals are positive for compression. [HFS model](../models/gazebo-fr3-hfs.md) · [Initial pose](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) · [Contact parameters](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

## Controller and interfaces

The X controller combines the quintic reference acceleration, position and velocity feedback, and the task inertia and bias from a two-joint Pinocchio model reduction. The X integral term starts at the end of the move. The Z branch uses compression feedforward with force gains set to zero in the default YAML. The wrench maps through the X and Z rows of the software end-effector Jacobian to joints 2 and 4. Joints 1, 3, 5, 6 and 7 use their activation positions as feedback references. [Hybrid controller source](../../src/fr3_joint_controller/src/cartesian_hybrid_controller.cpp) · [ROS 2 plugin](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| Interface | Signal |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | HFS hardware models the joint dynamics residual and filters it at 5 Hz. The controller transforms the stiffness-frame force into the base frame and tares it. |
| `/cartesian_hybrid_controller/force_tracking` | `std_msgs/msg/Float64MultiArray` with force reference and estimate, commanded wrench components, software end-effector X and Z, X reference and measured velocities, phase code, and seven effort commands before backend gravity compensation |
| `/joint_states` | `sensor_msgs/msg/JointState` with simulated joint positions, velocities, and efforts |
| `/clock` and `contact.csv` | Bridged Gazebo simulation time and independently calculated sphere reaction, gap and velocity |

[HFS hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [Upstream controller guide](../../src/fr3_joint_controller/CARTESIAN_HYBRID_CONTROL.md)

## Configuration, build and recording

The run used remote `origin/main` at `17bc8b8` with the local vertical-wrist changes from `b5886a7` carried forward in the shared controller source and plugin manifest. The launch selected `fr3_contact_controller/CartesianHybridController`. It combines the upstream YAML with the HFS frame transforms and writes the resolved settings to the run directory. The X move lasts 40 s, then holds the endpoint for 1 s before unloading. Compression ramps over 2 s in each direction. Changes to YAML take effect at launch. [Upstream YAML](../../src/fr3_joint_controller/cartesian_hybrid_controller.yaml) · [HFS YAML](../../src/fr3_hmfc/config/cartesian-hybrid-hfs.yaml) · [Resolved YAML](../../results/gazebo-fr3-hfs-cartesian-hybrid/fr3_hfs_controllers.yaml) · [Local wrist patch](../../results/gazebo-fr3-hfs-cartesian-hybrid/controller-local.patch)

Use `./scripts/build.sh` for a fresh workspace. For an existing build, source the simulation environment and rebuild the two relevant packages.

```bash
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py gui:=false \
  auto_activate:=false output_dir:="$out"
```

Source the same environment in each terminal. Set the same `out` and start the recorder before activation.

```bash
ros2 run controller_manager spawner cartesian_hybrid_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_controller/force_tracking
```

Once both topics are subscribed, use a separate terminal to activate the controller and save the interface lists.

```bash
ros2 control set_controller_state cartesian_hybrid_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

Record through the terminal phase and torque ramp-down. Stop the recorder and then Gazebo with Ctrl+C to flush their output. Run the analysis from the workspace root. [Analysis script](../../scripts/gazebo_fr3_hfs_cartesian_hybrid_report.py) · [Build log](../../evidence/build-hfs-cartesian-hybrid.log)

```bash
python3 scripts/gazebo_fr3_hfs_cartesian_hybrid_report.py "$out"
```

## Verification and results

The headless run progressed from `taring` to `force_control` and reached `complete` at 42.9 s after activation. The recorder confirmed that the selected controller claimed all seven effort interfaces and that every commanded effort reached zero after unload. The first force-control sample was at 0.263 s. The analytic sphere reaction first became positive at 0.507 s.

| Quantity | Observed result |
| --- | ---: |
| Commanded and measured X travel | 10.0 mm and 10.0 mm |
| X position RMSE and maximum absolute error during force control | 2.01 µm and 15.7 µm |
| X velocity RMSE during force control | 0.0271 mm/s |
| Mean X position error during the sampled endpoint hold | +2.05 µm |
| Sampled 3 N plateau duration | 39.0 s |
| Mean estimated force and analytic reaction on the plateau | 2.98 N and 2.98 N |
| Estimated force and analytic reaction RMSE on the plateau | 0.0174 N and 0.0174 N |
| Peak analytic reaction | 2.98 N |
| Initial sphere clearance and minimum stem clearance | 0.100 mm and 12.1 mm |
| Peak commanded efforts on joints 2 and 4 | 1.70 N·m and 1.40 N·m |

The analytic reaction stayed positive throughout the sampled 3 N plateau. X errors compare measured and reference signals in the same controller messages. Force errors use the constant-reference interval for each signal. The plots align controller telemetry with Gazebo contact and joint timestamps using the median offset between the ROS bag simulation stamp and controller elapsed time. The largest remaining offset before completion was 41.0 ms.

## Curves and data

![End-effector position and velocity](../figures/gazebo-fr3-hfs-cartesian-hybrid/cartesian.png)

![Contact force, commanded wrench and sphere gap](../figures/gazebo-fr3-hfs-cartesian-hybrid/force.png)

![Seven joint positions and velocities](../figures/gazebo-fr3-hfs-cartesian-hybrid/joints.png)

![Controller torque commands and Gazebo joint effort](../figures/gazebo-fr3-hfs-cartesian-hybrid/effort.png)

[Cartesian tracking PDF](../figures/gazebo-fr3-hfs-cartesian-hybrid/cartesian.pdf) · [Force and inputs PDF](../figures/gazebo-fr3-hfs-cartesian-hybrid/force.pdf) · [Joint motion PDF](../figures/gazebo-fr3-hfs-cartesian-hybrid/joints.pdf) · [Joint effort PDF](../figures/gazebo-fr3-hfs-cartesian-hybrid/effort.pdf)

[ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid/bag/metadata.yaml) · [Hybrid telemetry](../../results/gazebo-fr3-hfs-cartesian-hybrid/hybrid_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-hybrid/joint_states.csv) · [Analytic contact](../../results/gazebo-fr3-hfs-cartesian-hybrid/contact.csv) · [Metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid/validation.json) · [Launch log](../../results/gazebo-fr3-hfs-cartesian-hybrid/launch.log)
