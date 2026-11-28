# FR3 HFS IAC1E2

[English](gazebo-fr3-hfs-iac1e2.md) | [简体中文](zh-cn/gazebo-fr3-hfs-iac1e2.md)

The IAC1E2 controller tracks a horizontal sphere-center trajectory with a 3 N force target. Its initial effective angle is 5° on the horizontal HFS table.

## Quick start

From the built workspace, launch the experiment. Gazebo stays open after the controller ramps its effort to zero.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gui"
```

The controller tares the unloaded force estimate, establishes contact, and follows the 40 s quintic reference. Close the window or press Ctrl+C to end Gazebo. [Launch entry](../../src/fr3_hmfc/launch/cartesian-hybrid-iac1-hfs.launch.py)

## Model and contact

The HFS scene uses the seven-joint FR3, Franka Hand, and fixed 25 mm sphere. The controller's X/Z task point is 179 mm along the flange Z axis, at the sphere center. The initial sphere clearance is 0.100 mm. The analytic contact acts through the sphere center with normal stiffness $10^6$ N/m and damping $10^3$ N·s/m. The tangential force is zero. The hardware backend supplies gravity compensation. [HFS scene](../models/gazebo-fr3-hfs.md) · [HFS hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

The 80 mm reference stays within the 0.30 rad active-joint excursion limit. With the other joints fixed at the HFS initial pose, inverse kinematics gives a joint-4 excursion of 0.248 rad over 80 mm and 0.312 rad over 100 mm.

## Controller and interfaces

The X/Z sphere-center Jacobian for joints 2 and 4 defines the reduced task inertia. The other five joints track their activation positions under separate joint feedback. Pinocchio supplies the mass matrix and Coriolis terms. The controller uses central differences of the Jacobian and task inertia along the active-joint velocity.

During established contact, the controller evaluates the IAC1E2 momentum correction and task wrench,

$$
\bar\theta=\hat\theta-\gamma T_c^T\Lambda\dot p,\quad
F=\eta+\Lambda u_p-\bar n u_f,\quad
\dot{\hat\theta}=\gamma T_c^T(\Lambda u_p+\dot\Lambda\dot p+\bar n(f_m-u_f)).
$$

The feedback command is $u_f=f_d+k_f(f_d-f_m)$ with an upper bound of 10 N. Effort and slew limits apply to the mapped $J^TF$ command. The controller advances its estimate with forward Euler after the handoff and on updates where the active efforts are applied without clipping. The theorem uses a continuous-time model with rigid contact, exact force measurement and ideal actuation. This run uses compliant contact, a filtered force estimate and discrete control. [Theory](../../../hmfc/docs/TCST26-1104.md#iac1e2) · [IAC1E2 core](../../src/fr3_joint_controller/src/cartesian_hybrid_iac1_controller.cpp) · [ROS 2 plugin](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| Interface | Signal |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | Joint dynamics residual converted to stiffness-frame force by the HFS hardware, with 5 Hz torque filtering. The controller transforms to base coordinates, tares, and takes the X/Z magnitude. |
| `/cartesian_hybrid_iac1_controller/force_tracking` | Force reference and feedback, X/Z reference and motion, task wrench, active phase, estimator states, and seven pre-gravity effort commands. |
| `/joint_states` | All seven joint positions, velocities and measured efforts. |
| `/clock`, `contact.csv` | Gazebo simulation time and independent sphere-center kinematics and contact force. |

## Configuration, build and recording

The launch combines the controller defaults with the HFS task-point transform, 80 mm reference and 5° initial angle. The baseline gains are $k_p=25$, $k_v=22$, $k_f=1$ and $\gamma=0.001$. Set `adaptation_gamma:=0.04` at launch to repeat the gain comparison. The physics step is 50 µs. The configured controller update rate is 5 kHz. The contact plugin logs at 1 kHz and the controller publishes telemetry approximately every 20 ms of simulation time. [Controller defaults](../../src/fr3_joint_controller/cartesian_hybrid_iac1_controller.yaml) · [HFS overrides](../../src/fr3_hmfc/config/cartesian-hybrid-iac1-hfs.yaml)

For an existing build, rebuild the two packages and launch with automatic activation disabled.

```bash
source scripts/simulation_env.sh
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=false \
  auto_activate:=false output_dir:="$out"
```

In another terminal, source the same environment, use the same `out`, and start the recorder.

```bash
ros2 run controller_manager spawner cartesian_hybrid_iac1_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_iac1_controller/force_tracking
```

Once both subscriptions are ready, activate the controller in a third sourced terminal and save the controller and interface lists.

```bash
ros2 control set_controller_state cartesian_hybrid_iac1_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

Record through completion and zero effort. Stop the recorder and Gazebo with Ctrl+C, then analyze the run.

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"
```

## Verification and results

The compiled controller matched an independent calculation at five HFS configurations with signed active-joint velocities. The maximum differences were $6.04\times10^{-14}$ N·m in joint effort and $9.61\times10^{-16}$ rad/s in the estimator update rate. [Formula check](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/formula_check.txt)

The headless Gazebo run entered confirmed contact at 0.364 s and reached `complete` at 40.4 s after activation. All seven effort commands reached zero. The recorded force command matched the unsaturated direct-feedback expression throughout confirmed contact.

| Quantity | Observed |
| --- | ---: |
| X reference and measured travel | 80 mm and 81.4 mm |
| X position RMSE and final error | 1.39 mm and +1.41 mm |
| X and Z velocity RMSE | 0.206 mm/s and 0.00428 mm/s |
| Effective angle | 5° to 4.45° |
| Mean and RMSE of settled normal reaction against 3 N | 2.91 N and 0.0947 N |
| Minimum normal reaction in confirmed contact | 2.88 N |
| Initial contact peak | 11.5 N at 0.332 s |
| Maximum excursions of joints 2 and 4 | 0.200 rad and 0.250 rad |

The initial force peak occurred during contact acquisition, before IAC1E2 started tracking. The settled force statistics start 0.5 s after contact confirmation. The controller and Gazebo timestamps are aligned using the median offset, with a maximum remaining offset of 0.300 ms before completion.

[Position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/tracking.pdf) · [Contact force and task wrench PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/force-and-wrench.pdf) · [Estimator PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/adaptation.pdf) · [Joint motion PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/joints.pdf) · [Joint effort PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/effort.pdf)

[Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/validation.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/bag/metadata.yaml) · [Controller telemetry](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/iac1e2_tracking.csv) · [Contact log](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/contact.csv) · [Analysis script](../../scripts/gazebo_fr3_hfs_iac1e2_report.py)

## Adaptation gain comparison

The gain comparison uses the same 80 mm reference, 40 s contact duration, 5° initial angle and 3 N force target. At the baseline reaction of about 2.91 N, the ideal small-angle equation $\dot z\simeq-\gamma fz$ gives a gain of approximately 0.0337 to reach 0.1° in 40 s. The repeat uses $\gamma=0.04$.

To reproduce the comparison, use the same recorder and activation sequence with a fresh output directory.

```bash
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=false \
  auto_activate:=false adaptation_gamma:=0.04 output_dir:="$out"
```

After both runs have been recorded and the baseline has been processed, analyze the higher-gain run against the baseline.

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out" \
  --baseline "$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1"
```

The resolved controller settings differed only in $\gamma$, and the generated robot and world descriptions matched after normalizing output paths. Both runs completed the 40 s contact interval with positive normal reaction and ramped all seven effort commands to zero. Times in the comparison are relative to the first confirmed-contact telemetry sample. The force RMSE uses the independent normal reaction from 0.5 s after that sample to the end of tracking.

| Quantity | $\gamma=0.001$ | $\gamma=0.04$ |
| --- | ---: | ---: |
| Final absolute effective-angle error | 4.45° | 0.0427° |
| Time to enter and remain within 0.1° | Beyond 40 s | 32.9 s |
| X position RMSE | 1.39 mm | 0.449 mm |
| Final X position error | +1.41 mm | +0.0142 mm |
| Z position RMSE | 0.535 µm | 0.610 µm |
| Normal-force RMSE against 3 N | 0.0947 N | 0.0310 N |
| Mean normal reaction over the final second | 2.91 N | 3.00 N |

The higher gain reduced X position RMSE by 67.8% and normal-force RMSE by 67.2%. The increase in Z position RMSE was 0.0744 µm. Its magnitude is consistent with the additional compression of the compliant contact as the normal reaction approached 3 N. Both runs recorded an 11.5 N first-contact peak before angle adaptation began.

[Comparison curves](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/figures/gain-comparison.pdf) · [Comparison metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/gain_comparison.json) · [Higher-gain run validation](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/validation.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/bag/metadata.yaml)
