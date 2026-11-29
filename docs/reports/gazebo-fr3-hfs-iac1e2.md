# FR3 HFS IAC1E2

[English](gazebo-fr3-hfs-iac1e2.md) | [简体中文](zh-cn/gazebo-fr3-hfs-iac1e2.md)

On the horizontal HFS table, IAC1E2 tracks an 80 mm sphere-center trajectory over 40 s with $f_d=3\,\mathrm{N}$ and an initial effective angle of 5°. The report covers two adaptation gains for each contact case, a force-feedback comparison with a vertical tool axis, and friction compensation with a held wrist or a vertical tool axis.

## 1 Run the case

From the built workspace, start the zero-friction baseline. Gazebo stays open after the controller ramps its effort to zero. Add `case:=friction` and select a fresh output directory to run the sliding-friction case.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gui"
```

The controller tares the unloaded force estimate, establishes contact, and follows the 40 s quintic reference. Close the window or press Ctrl+C to end Gazebo. [Launch entry](../../src/fr3_hmfc/launch/cartesian-hybrid-iac1-hfs.launch.py)

## 2 Contact and control

The HFS scene uses the seven-joint FR3, Franka Hand, and fixed 25 mm sphere. The controller's X/Z task point is 179 mm along the flange Z axis, at the sphere center. The initial sphere clearance is 0.100 mm. The analytic contact applies the normal reaction $f$ through the sphere center with normal stiffness $10^6$ N/m and damping $10^3$ N·s/m. With friction enabled, the contact plugin integrates tangential displacement during stick and projects the trial tangential force $F_t$ to $\|F_t\|\leq\mu f$. The tangential force acts at the sphere surface directly below the center. The HfsHardware backend supplies gravity compensation. [HFS scene](../models/gazebo-fr3-hfs.md) · [HFS hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [Analytic contact code](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

The 80 mm reference stays within the 0.30 rad active-joint excursion limit. With the other joints fixed at the HFS initial pose, inverse kinematics gives a joint-4 excursion of 0.248 rad over 80 mm and 0.312 rad over 100 mm.

### 2.1 Control law and interfaces

The submodule’s CartesianHybridIac1Controller implements IAC1E2. The components of the sphere-center position $p=[p_1\;p_2]^T$ and reference $p_d$ are base-frame X (tangential) and Z (normal). The position error is $e_p=p_d-p$. In the first two rows of the 4×2 tracking figure, the left column is tangential (mm) and the right column is normal (µm). Row 1 shows measured and reference displacements from the initial reference position, and row 2 shows signed position errors. Row 3 compares the physical normal reaction $f$, controller feedback $f_m$, and reference $f_d$ on the left, and shows parameter tracking on the right. Row 4 shows the tangential force components on the left and the tangential force magnitude and Coulomb limit $\mu f$ on the right. Row 4 is zero for the frictionless cases. The sphere-center Jacobian for joints 2 and 4 defines the reduced task inertia. In the wrist-hold cases, the other five joints track their activation positions under separate joint feedback. Pinocchio supplies the mass matrix and Coriolis terms. The controller uses central differences of the Jacobian and task inertia along the active-joint velocity.

During established contact, the controller evaluates the IAC1E2 momentum correction and task wrench,

$$
\beta=-\gamma T_c^T\Lambda\dot p,\quad \bar\theta=\hat\theta+\beta,\quad
F=\eta+\Lambda u_p-\bar n u_f,\quad
\dot{\hat\theta}=\gamma T_c^T(\Lambda u_p+\dot\Lambda\dot p+\bar n(f_m-u_f)).
$$

The force error is $e_f=f_d-f_m$, and the compression command $u_f=f_d+k_f e_f$ has an upper bound of 10 N. Tangential friction contributes to the X/Z magnitude when that feedback mode is selected. The contact log independently records the physical normal reaction $f$. Effort and slew limits apply to the mapped $J^TF$ command. The controller advances its estimate with forward Euler after the handoff and on updates where the active efforts are applied without clipping. The theorem uses a continuous-time model with rigid contact, exact force measurement and ideal actuation. The simulations use compliant contact, a filtered force estimate and discrete control. [Theory](../../../hmfc/docs/TCST26-1104.md#iac1e2-task-space-control-with-direct-force-feedback) · [IAC1E2 core](../../src/fr3_joint_controller/src/cartesian_hybrid_iac1_controller.cpp) · [ROS 2 plugin](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| Interface | Signal |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | Joint dynamics residual converted to stiffness-frame force by the HFS hardware, with 5 Hz torque filtering. The controller transforms to base coordinates and tares the force before taking the X/Z magnitude or the signed Z component. |
| `/cartesian_hybrid_iac1_controller/force_tracking` | Force reference and feedback, X/Z reference and motion, task wrench, active phase, estimator states, and seven pre-gravity effort commands. |
| `/joint_states` | All seven joint positions, velocities and measured efforts. |
| `/clock`, `contact.csv` | Gazebo simulation time and independent sphere-center kinematics and contact force. |

## 3 Record and check a repeat

The launch combines the controller defaults with the HFS task-point transform, 80 mm reference and 5° initial angle. The baseline gains are $k_p=25$, $k_v=22$, $k_f=1$ and $\gamma=0.001$. The runs use ROS 2 Jazzy and Gazebo Harmonic with a 50 µs physics step. The configured controller update rate is 5 kHz. The contact plugin logs at 1 kHz and the controller publishes telemetry approximately every 20 ms of simulation time. [Controller defaults](../../src/fr3_joint_controller/cartesian_hybrid_iac1_controller.yaml) · [HFS overrides](../../src/fr3_hmfc/config/cartesian-hybrid-iac1-hfs.yaml)

| Contact case | Launch argument | Validated adaptation gains |
| --- | --- | --- |
| Zero friction, $\mu=0$ | `case:=default` | 0.001, 0.04 |
| Sliding friction, $\mu=0.4$ | `case:=friction` | 0.001, 0.4 |
| Sliding friction with vertical tool axis, $\mu=0.4$ | `case:=friction wrist:=vertical` with `force_feedback:=magnitude` or `force_feedback:=base-z` | 0.4 |
| Friction compensation with a held wrist | `case:=friction wrist:=hold friction_compensation:=true` / `friction_compensation:=estimated` | 0.4 |
| Friction compensation with vertical tool axis | `case:=friction wrist:=vertical friction_compensation:=true` / `friction_compensation:=estimated` | 0.4 |

Set the gain with `adaptation_gamma:=VALUE`. Individual run plots use time since controller activation. The archived metric `end_x_error_mm` uses measured minus reference.

All cases share the same Cartesian and force reference settings. The vertical-wrist cases start from the aligned HFS pose. The held-wrist compensation cases start from the sliding-friction baseline pose. Select the contact case and gain from the table and use a fresh output directory. For an existing build, rebuild the two packages and launch with automatic activation disabled.

```bash
source scripts/simulation_env.sh
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=default adaptation_gamma:=0.001 \
  gui:=false auto_activate:=false output_dir:="$out"
```

In another terminal, source the same environment, use the same `out`, and start the recorder.

```bash
ros2 run controller_manager spawner cartesian_hybrid_iac1_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_iac1_controller/force_tracking
```

Once both subscriptions are ready, activate the controller in a third sourced terminal. After tracking completes and the effort commands reach zero, save the controller and hardware interface lists while Gazebo is running.

```bash
ros2 control set_controller_state cartesian_hybrid_iac1_controller active
# After completion and zero effort
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

Record through completion and zero effort. Stop the recorder and Gazebo with Ctrl+C, then analyze the run.

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"
```

## 4 Full-information hardware baseline

FR3 Run 04 used the Cartesian hybrid controller on a horizontal table. In FIC 1 notation, the known unit tangent $T=[1\;0]^T$ and unit normal $n=[0\;1]^T$ lie along base X and Z, respectively. The task point $p=[p_1\;p_2]^T$ is the software end effector. The tangential reference $p_{d,1}$ specified a 100 mm quintic move over 40 s and a 1 s hold. The subsequent IAC1E2 simulations use the sphere center and an 80 mm reference. [FIC 1 notation](../../../hmfc/docs/TCST26-1104.md#fic-1-task-space-tracking) · [Run 04 configuration](gazebo-fr3-hfs-hybrid-run04-friction.md)

The normal-force reference $f_d$ reached a 3 N plateau with 0.100 s ramps at loading and unloading. The scalar force reading $f_m$ is the tared base-Z external force estimate. The plots show the two components $F_1$ and $F_2$ of the task-space command $F$. The recorded compression command satisfies $u_f=f_d$, so $F_2=-u_f$.

| Metric | Hardware result |
| --- | ---: |
| Reference and measured tangential travel | 100 mm and 98.2 mm |
| $e_{p,1}$ RMSE and value at 40 s | 1.54 mm and +1.75 mm |
| $\dot e_{p,1}$ RMSE | 1.41 mm/s |
| Sliding $f_m$ mean and standard deviation | 2.73 N and 0.372 N |
| Sliding $e_f$ RMSE | 0.462 N |
| Sliding means of $\widehat F_{t,x}$, $\widehat F_{t,y}$, and $\|\widehat F_t\|$ | −1.23 N, −0.285 N, and 1.28 N |
| Peak $f_m$ in the first second | 9.76 N at 0.260 s |
| Maximum excursions of joints 2 and 4 | 0.265 rad and 0.303 rad |

Time starts at the onset of the force reference ramp. The tangential displacements $\Delta p_1$ and $\Delta p_{d,1}$ share the origin $p_{d,1}(0)$. The normal displacement $\Delta p_2$ is relative to $p_2(0)$. The errors are $e_{p,1}=p_{d,1}-p_1$ and $e_f=f_d-f_m$. Motion metrics use 0–40 s, and force statistics use the 5–35 s sliding window. The controller reached `complete` at 41.1 s, after which all seven torque commands $\tau$ went to zero.

### 4.1 Tracking summary

The summary follows the 4×2 layout used in simulation. Panel (2,2) sets the normal displacement reference to $\Delta p_{d,2}=0$ relative to the position at the onset of the force-reference ramp, giving $e_{p,2}=-\Delta p_2$. Panel (3,2) shows the known table angle $\theta=0^\circ$. Panel (4,1) shows the estimated base X and Y components of tangential force, and panel (4,2) shows their magnitude $\|\widehat F_t\|$.

The inverse-dynamics estimate uses the HFS model with the Franka Hand and fixed spherical tool, together with the seven recorded joint positions, velocities, and measured torques $q,\dot q,\tau_m$. The joint states are resampled at about 30 Hz, and $\dot q$ is low-pass filtered at 3 Hz before differentiation. The estimator subtracts the per-joint median over the pre-contact interval from −0.390 to −0.020 s from the inverse-dynamics residual $M(q)\ddot q+C(q,\dot q)\dot q+G(q)-\tau_m$, then low-pass filters the result at 3 Hz. With $C$ at the bottom of the sphere, it fits $J_C^T\widehat F_e$ to the seven residual torques by least squares. On the horizontal table, the base X and Y components of $\widehat F_e$ give the tangential force estimate. Its magnitude depends on the payload model and torque offset calibration. [Loaded-tool model](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.urdf.xacro)

![Run 04 full-information hardware tracking summary](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking-summary.png)

![Run 04 task-space force commands](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/task-force.png)

[Tracking summary PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking-summary.pdf) · [Position and velocity PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking.pdf) · [Normal force feedback and reference PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/force.pdf) · [Task-space force commands PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/task-force.pdf) · [Joint motion PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/joints.pdf) · [Commanded and measured joint torque PDF](../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/effort.pdf)

From the workspace root, regenerate the figures from the original hardware bag.

```bash
source scripts/simulation_env.sh
python3 scripts/gazebo_fr3_hfs_run04_report.py results/hfs-run04-hardware-baseline
```

[Hardware bag](../../data/hybrid_run_04_0/hybrid_run_04_0.mcap) · [Estimated tangential force CSV](../../results/hfs-run04-hardware-baseline/tangential_force_estimate.csv) · [Validation metrics](../../results/hfs-run04-hardware-baseline/validation.json) · [Analysis script](../../scripts/gazebo_fr3_hfs_run04_report.py)

## 5 Simulation baseline

### 5.1 Adaptation gain 0.001

The compiled controller matched an independent calculation at five HFS configurations with signed active-joint velocities. The maximum differences were $6.04\times10^{-14}$ N·m in joint effort and $9.61\times10^{-16}$ rad/s in the estimator update rate. [Formula check](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/formula_check.txt)

The headless Gazebo run entered confirmed contact at 0.364 s and reached `complete` at 40.4 s after activation. All seven effort commands reached zero. The recorded force command matched the unsaturated direct-feedback expression throughout confirmed contact.

| Quantity | Observed |
| --- | ---: |
| X reference and measured travel | 80 mm and 81.4 mm |
| RMSE and final value of $e_{p,1}$ | 1.39 mm and −1.41 mm |
| X and Z velocity RMSE | 0.206 mm/s and 0.00428 mm/s |
| Effective angle | 5° to 4.45° |
| Mean and RMSE of settled normal reaction against 3 N | 2.91 N and 0.0947 N |
| Minimum normal reaction in confirmed contact | 2.88 N |
| Initial contact peak | 11.5 N at 0.332 s |
| Maximum excursions of joints 2 and 4 | 0.200 rad and 0.250 rad |

The initial force peak occurred during contact acquisition, before IAC1E2 started tracking. The settled force statistics start 0.5 s after contact confirmation. The controller and Gazebo timestamps are aligned using the median offset, with a maximum remaining offset of 0.300 ms before completion.

#### 5.1.1 Tracking summary

![Tracking summary](../figures/gazebo-fr3-hfs-iac1e2/mu0-gamma001/tracking-summary.png)

[Position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/tracking.pdf) · [Contact force and task wrench PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/force-and-wrench.pdf) · [Estimator PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/adaptation.pdf) · [Joint motion PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/joints.pdf) · [Joint effort PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/effort.pdf)

[Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/validation.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/bag/metadata.yaml) · [Controller telemetry](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/iac1e2_tracking.csv) · [Contact log](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/contact.csv) · [Analysis script](../../scripts/gazebo_fr3_hfs_iac1e2_report.py)

### 5.2 Comparison with adaptation gain 0.04

The gain comparison uses the same 80 mm reference, 40 s contact duration, 5° initial angle and 3 N force target. At the baseline reaction of about 2.91 N, the ideal small-angle equation $\dot z\simeq-\gamma fz$ for $z=\bar\theta-\theta$ gives a gain of approximately 0.0337 to reach 0.1° in 40 s. The repeat uses $\gamma=0.04$.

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
| Final value of $e_{p,1}$ | −1.41 mm | −0.0142 mm |
| Z position RMSE | 0.535 µm | 0.610 µm |
| Normal-force RMSE against 3 N | 0.0947 N | 0.0310 N |
| Mean normal reaction over the final second | 2.91 N | 3.00 N |

The higher gain reduced X position RMSE by 67.8% and normal-force RMSE by 67.2%. The increase in Z position RMSE was 0.0744 µm. Its magnitude is consistent with the additional compression of the compliant contact as the normal reaction approached 3 N. Both runs recorded an 11.5 N first-contact peak before angle adaptation began.

The following figure shows the $\gamma=0.04$ run.

#### 5.2.1 Tracking summary

![Tracking summary](../figures/gazebo-fr3-hfs-iac1e2/mu0-gamma004/tracking-summary.png)

[Comparison curves](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/figures/gain-comparison.pdf) · [Comparison metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/gain_comparison.json) · [Higher-gain run validation](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/validation.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/bag/metadata.yaml)

## 6 Sliding friction simulation

### 6.1 Sliding-friction baseline

#### 6.1.1 Adaptation gain 0.001

The sliding-friction baseline uses $\mu=0.4$ and $\gamma=0.001$. The headless run reached `complete` at 40.4 s after activation and all seven effort commands subsequently reached zero. The minimum normal reaction during confirmed contact was 2.99 N. The contact plugin recorded 31.7 s of slip and every sampled tangential force remained within the Coulomb limit. The force peak of 11.0 N occurred during contact acquisition.

| Signal | Measurement |
| --- | ---: |
| X reference and measured travel | 80 mm and 74.2 mm |
| RMSE and final value of $e_{p,1}$ | 5.23 mm and +5.82 mm |
| X and Z velocity RMSE | 0.367 mm/s and 0.00359 mm/s |
| Mean normal reaction and RMSE against 3 N | 3.22 N and 0.229 N |
| Mean force feedback magnitude | 3.42 N |
| Median X friction during slip | −1.30 N |
| Initial and final effective angle | 5° and 6.85° |

Motion and force feedback metrics use the confirmed-contact interval. The normal reaction mean and RMSE start 0.5 s after contact confirmation. Plot times are relative to controller activation. Positive X is the commanded travel direction.

##### 6.1.1.1 Tracking summary

The final value $e_{p,1}=+5.82\,\mathrm{mm}$ is the shortfall along the tangent.

![Tracking summary](../figures/gazebo-fr3-hfs-iac1-friction/tracking-summary.png)

The controller feedback $f_m$ is the magnitude of the tared X/Z force estimate. The reference $f_d$ is 3 N during confirmed contact, with $e_f=f_d-f_m$ and $u_f=f_d+k_f e_f$. The combined force plot also shows the physical normal reaction $f$ and Cartesian force command components $F_1$ and $F_2$.

The effective estimate $\bar\theta=\hat\theta+\beta$ combines the internal state $\hat\theta$ with the IAC1E2 momentum correction $\beta=-\gamma T_c^T\Lambda\dot p$. The table angle is $\theta=0^\circ$.

[Position and velocity](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/tracking.pdf) · [Contact force and task wrench](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/force-and-wrench.pdf) · [Adaptation](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/adaptation.pdf) · [Joint position and velocity](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/joints.pdf) · [Joint torques](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/effort.pdf)

[Run metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/bag/metadata.yaml)

#### 6.1.2 Adaptation gain 0.4

The repeat uses $\gamma=0.4$ in place of the baseline $\gamma=0.001$. Both runs use $\mu=0.4$, the same HFS model and initial pose, an 80 mm reference over 40 s, and $f_d=3\,\mathrm{N}$. The resolved controller configurations differ only in the adaptation gain. [Configuration check](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/configuration_check.json)

The controller reached `complete` at 40.4 s after activation, and all seven effort commands reached zero. The minimum normal reaction during confirmed contact was 2.80 N. The contact log recorded 34.0 s of slip, with the tangential force within the Coulomb limit. The normal reaction peaked at 11.5 N during contact acquisition.

| Signal | Measurement |
| --- | ---: |
| X reference and measured travel | 80 mm and 79.9 mm |
| RMSE and final value of $e_{p,1}$ | 0.383 mm and +0.0508 mm |
| RMSE of $e_{p,2}$ | 0.421 µm |
| X and Z velocity RMSE | 0.210 mm/s and 0.00498 mm/s |
| Mean normal reaction $f$ and RMSE against 3 N | 2.83 N and 0.184 N |
| Mean force feedback $f_m$ and RMSE against $f_d$ | 3.02 N and 0.0525 N |
| Median X friction during slip | −1.12 N |
| Initial and final effective estimate $\bar\theta$ | 5.00° and 22.0° |

Relative to the baseline, the tangential position RMSE decreased by 92.7% and the force feedback RMSE by 88.4%. The effective estimate ended farther from the horizontal table angle $\theta=0^\circ$.

##### 6.1.2.1 Tracking summary

![Tracking summary](../figures/gazebo-fr3-hfs-iac1-friction-gamma04/tracking-summary.png)

[Tracking summary PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/tracking-summary.pdf)

[Position and velocity](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/tracking.pdf) · [Contact force and task wrench](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/force-and-wrench.pdf) · [Joint position and velocity](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/joints.pdf) · [Joint torques](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/effort.pdf)

[Run metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/bag/metadata.yaml)

### 6.2 Vertical tool axis

Both runs use $\mu=0.4$, $\gamma=0.4$ and the same aligned initial pose. They compare the magnitude $f_m=\sqrt{\hat F_x^2+\hat F_z^2}$ with the signed normal component $f_m=\hat F_z$, where $\hat F$ is the tared force estimate in the base frame. The chosen scalar feeds both the compression command $u_f$ and the IAC1E2 estimator. Positive Z is the direction of the table reaction.

The target tool direction in the base frame is $a_d=[0\;0\;-1]^T$, the downward normal to the horizontal table. The wrist geometry converts this fixed direction to a time-varying joint reference $q_{6,d}$. Joint 5 aligns the joint-6 axis with the table plane, and joint 6 turns the shaft toward $a_d$. If $a_6^\ast$ is the aligned joint-6 axis and $\widetilde a$ is the shaft direction after the predicted joint-5 rotation, all expressed in the base frame, the angle reference is

$$
q_{6,d}=q_6+\operatorname{atan2}\!\left((a_6^\ast)^T(\widetilde a\times a_d),\,\widetilde a^T a_d\right).
$$

Both joints use the existing wrist PD gains and angular velocity feedforward. IAC1E2 continues to control the sphere-center task through joints 2 and 4 using its two-joint reduced model. The existing HFS aligned pose and its table height start the sphere about 0.100 mm above the surface. [Wrist control](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp) · [Aligned initial state](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_vertical_initial.json)

#### 6.2.1 X/Z magnitude feedback

Run the magnitude-feedback case with Gazebo left open after tracking. For recording, use `gui:=false auto_activate:=false` and follow the common recording procedure.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  force_feedback:=magnitude adaptation_gamma:=0.4 gui:=true \
  output_dir:="$PWD/results/iac1e2-hfs-vertical-gui"
```

An initial run reached the 0.30 rad joint-4 excursion limit at 33.4 s. Inverse kinematics along the 80 mm reference with the shaft held vertical gave a joint-4 excursion of 0.315 rad, within the URDF position limits. The completed protocol uses a 0.33 rad excursion limit for the moving joints in this wrist mode. [Kinematic check and run settings](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/wrist_configuration_check.json) · [Initial run bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04/bag/metadata.yaml)

The retest reached `complete` at 40.4 s after activation and all seven effort commands reached zero. The excursion of joint 4 was 0.321 rad. Contact persisted throughout tracking, with 33.9 s of slip and a minimum normal reaction of 2.23 N.

The geometric tilt $\alpha$ is the angle between the actual shaft and $a_d$. It is reconstructed from the recorded seven-joint positions and the generated URDF. Sliding statistics use the joint samples in contact-log intervals with nonzero slip time. The $q_{6,d}$ trace comes from the controller telemetry.

| Signal | Measurement |
| --- | ---: |
| Shaft tilt $\alpha$ during slip, maximum and RMS | 0.0349° and 0.0337° |
| Maximum shaft tilt during confirmed tracking | 0.0705° |
| Joint-6 tracking RMSE against $q_{6,d}$ | 0.0374° |
| X reference and measured travel | 80 mm and 79.9 mm |
| RMSE and final value of $e_{p,1}$ | 0.742 mm and +0.0802 mm |
| RMSE of $e_{p,2}$ | 0.929 µm |
| Mean normal reaction $f$ and RMSE against 3 N | 2.85 N and 0.169 N |
| Mean force feedback $f_m$ and RMSE against $f_d$ | 3.04 N and 0.0600 N |
| Final effective estimate $\bar\theta$ | 22.0° |

![Tool-axis tilt and joint-6 reference tracking](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical/vertical-wrist.png)

![Tracking summary with a vertical tool axis](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical/tracking-summary.png)

[Wrist PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/vertical-wrist.pdf) · [Tracking summary PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/tracking-summary.pdf) · [Position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/tracking.pdf) · [Contact force and task command PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/force-and-wrench.pdf) · [Joint positions and velocities PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/joints.pdf) · [Joint torques PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/effort.pdf)

[Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/bag/metadata.yaml)

#### 6.2.2 Base-frame Z feedback

The controller uses the tared base-frame Z component for `force_feedback:=base-z`. The same Z feedback is used in $u_f$ and the parameter update. For a repeat, use this launch command with the common recording procedure.

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-vertical-base-z-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  force_feedback:=base-z adaptation_gamma:=0.4 gui:=false auto_activate:=false output_dir:="$out"
```

After recording, analyze the new bag and generate the comparison against the processed magnitude-feedback run.

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out" \
  --feedback-baseline "$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full"
```

The run reached `complete` at 40.4 s after activation. Contact persisted through tracking, with 33.9 s of slip and all seven effort commands reaching zero after completion. The maximum shaft tilt during slip was 0.0358°. The joint-6 tracking RMSE was 0.0377°. The measured X travel was 80.9 mm, with a tangential position RMSE of 0.480 mm and final error $e_{p,1}=-0.851\,\mathrm{mm}$.

![Tracking summary with base-frame Z force feedback](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/tracking-summary.png)

![Tool-axis tilt and joint-6 reference tracking with base-frame Z feedback](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/vertical-wrist.png)

[Tracking summary PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/tracking-summary.pdf) · [Wrist PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/vertical-wrist.pdf) · [Position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/tracking.pdf) · [Contact force and task command PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/force-and-wrench.pdf) · [Joint position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/joints.pdf) · [Joint torque PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/effort.pdf)

[Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/bag/metadata.yaml)

#### 6.2.3 Comparison of normal force and parameter estimates

The resolved robot and world descriptions match after normalizing output paths. The controller configurations differ only in feedback mode. Time zero in the comparison is the first confirmed-contact sample. The settled normal-force statistics start 0.5 s after that sample. Feedback and angle RMSE use the full confirmed-contact tracking interval.

| Metric | X/Z magnitude | Base-frame Z |
| --- | ---: | ---: |
| Mean settled normal reaction $f$ | 2.85 N | 2.87 N |
| Settled $f$ RMSE against $f_d=3\,\mathrm{N}$ | 0.169 N | 0.143 N |
| Mean $f$ over the final second | 2.80 N | 2.83 N |
| Feedback $f_m$ RMSE against $f_d$ | 0.0600 N | 0.146 N |
| Final effective estimate $\bar\theta$ | 22.0° | 23.8° |
| RMSE of $\bar\theta-\theta$ | 20.4° | 22.0° |

With base-frame Z feedback, the physical normal-force RMSE fell by 15.3%. The feedback trace follows the physical normal reaction more closely, including its residual shortfall relative to 3 N. The effective angle ended 1.80° farther from the true table angle $\theta=0^\circ$.

![Matched comparison of true normal force, controller feedback, and effective angle](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/force-feedback-comparison.png)

[Comparison PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/force-feedback-comparison.pdf) · [Comparison metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/force_feedback_comparison.json)

### 6.3 Friction compensation with a held wrist

Both runs use the same seven-joint initial configuration and table height as the $\gamma=0.4$ sliding-friction baseline in Section 6.1.2. The initial gap below the sphere is 0.100 mm. Joints 5 and 6 hold their initial angles from controller activation. Both runs retain the horizontal table, $\mu=0.4$, the 80 mm / 40 s trajectory, the 3 N force reference, and the 0.30 rad active-joint excursion limit. The controller uses the analytic X/Z resultant $f_m=\sqrt{F_x^2+F_z^2}$ and applies the 12 N guard to that signal. The true-geometry run uses the horizontal table normal and tangent. The estimated-geometry run uses the previous control step's IAC1E2 effective angle $\bar\theta$.

Both runs use the same discrete compensation law. Let $k$ index the control cycle and let $\vartheta_k$ be the angle used for compensation. The unit tangent $T_k$ and normal $n_k$ are expressed in the base-frame X/Z plane.

$$
\vartheta_k=
\begin{cases}
0, & \text{true geometry},\\
\bar\theta_{k-1}, & \text{estimated geometry},
\end{cases}
\qquad
T_k=\begin{bmatrix}\cos\vartheta_k\\\sin\vartheta_k\end{bmatrix},
\qquad
n_k=\begin{bmatrix}-\sin\vartheta_k\\\cos\vartheta_k\end{bmatrix}.
$$

The sphere radius $r=12.5\,\mathrm{mm}$ is the distance from the sphere center to the contact point. The compensation uses the point $p-rn_k$ in the X/Z plane. Let $J$ be the sphere-center X/Z translational Jacobian and let $J_{\omega_y}$ be the base-frame Y angular-velocity Jacobian row, so that $\omega_y=J_{\omega_y}\dot q$. The tangential contact-point velocity and the normal force used for Coulomb clipping are

$$
J_{C,t,k}=T_k^T J-rJ_{\omega_y},\qquad
v_{C,t,k}=J_{C,t,k}\dot q=T_k^T\dot p-r\omega_y,\qquad
\widehat f_{n,k}=\max\!\left(0,n_k^T[F_x\;F_z]^T\right).
$$

Let $\widehat F_{t,k}$ be the signed friction prediction along $T_k$, $k_t$ the tangential stiffness, and $\Delta t$ the control period. The controller initializes the prediction to zero at activation. Each update projects the previous prediction onto the current tangent, integrates the elastic tangential force, and clips it to the Coulomb bound.

$$
\widehat F_{t,k}=\operatorname{clip}\!\left(
  \widehat F_{t,k-1}T_k^T T_{k-1}-k_t\Delta t\,v_{C,t,k},
  -\mu\widehat f_{n,k},\,\mu\widehat f_{n,k}
\right).
$$

The subscript $a$ selects joints 2 and 4. Adding $F_{\mathrm{comp},k}$ to the task-space command $F$ in Section 2.1 yields the additional joint torque $\tau_{\mathrm{comp},a,k}$.

$$
F_{\mathrm{comp},k}=-J_a^{-T} J_{C,t,a,k}^T\widehat F_{t,k},
\qquad
\tau_{\mathrm{comp},a,k}=J_a^T F_{\mathrm{comp},k}
=-J_{C,t,a,k}^T\widehat F_{t,k}.
$$

For true geometry, $v_{C,t,k}=\dot p_1-r\omega_y$, $\widehat f_{n,k}=F_z$, and $T_k^T T_{k-1}=1$. The estimated-geometry run uses $\bar\theta_{k-1}$ to compute the tangent, normal, and contact point. Both runs use the true resultant magnitude $f_m=f=\sqrt{F_x^2+F_z^2}$ for the compression command and the parameter update. [IAC1E2 controller](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

Launch the true-geometry run with the following command and follow Section 3 to record and analyze the run. For estimated geometry, use `friction_compensation:=estimated` and a fresh output directory.

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-hold-compensated-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=hold \
  friction_compensation:=true adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

Short runs verified contact acquisition for each geometry before either full trajectory was recorded. The generated URDF and world matched the friction baseline, and the resolved controller configurations added only friction-compensation parameters. Both runs confirmed contact about 0.384 s after activation and held contact until deactivation. The peak physical normal force was 11.5 N in both runs, and neither triggered the 12 N resultant-force guard. [True-geometry contact check](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-contact-check/matched_start_check.json) · [Estimated-geometry contact check](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-contact-check/matched_start_check.json)

Both runs maintained contact through completion at 40.4 s and returned all seven effort commands to zero. Sample-by-sample checks confirmed that $f_m$ equaled the analytic X/Z resultant and that the compensating force stayed within the corresponding Coulomb bound.

| Metric | True geometry | Estimated geometry |
| --- | ---: | ---: |
| Actual X travel | 80.0 mm | 80.0 mm |
| Time spent sliding | 36.3 s | 36.3 s |
| Peak shaft tilt from base $-Z$ during sliding | 5.62° | 5.62° |
| Tangential position RMSE | 0.0895 mm | 0.0892 mm |
| Resultant force feedback RMSE relative to $f_d$ | 0.108 N | 0.107 N |
| Settled physical normal reaction $F_z$, mean | 2.89 N | 2.89 N |
| Settled $F_z$ RMSE relative to 3 N | 0.110 N | 0.110 N |
| Residual X force RMS | $3.95\times10^{-4}$ N | $9.34\times10^{-4}$ N |
| Final effective angle | 0.00313° | 0.00272° |
| Time for the effective angle to enter and stay within 0.1° of the true angle | 3.37 s | 3.84 s |

The angle-band times start at the first confirmed-contact sample. Residual X force is the sum of the actual X contact force and the base-frame X projection of the compensating force. Joint 4 reached a maximum excursion of 0.251 rad in both runs. The estimated-geometry run reached the angle band 0.465 s later and had a larger residual X force. Both terminal effective angles were within 0.01° of the true angle. The uncompensated baseline in Section 6.1.2 uses a filtered, tared resultant-force estimate, while both compensated runs use the analytic resultant. A comparison with that baseline therefore includes changes in both the feedback source and the compensation.

#### 6.3.1 True geometry

![IAC1E2 tracking with a held wrist and true-geometry compensation](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/tracking-summary.png)

![Friction compensation and residual X force with true geometry](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/friction-compensation.png)

![Shaft tilt and joint 6 position with true geometry](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/held-wrist.png)

[Figure PDFs](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/figures/) · [Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/bag/metadata.yaml)

#### 6.3.2 Estimated geometry

![IAC1E2 tracking with a held wrist and estimated-geometry compensation](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/tracking-summary.png)

![Friction compensation and residual X force with estimated geometry](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/friction-compensation.png)

![Shaft tilt and joint 6 position with estimated geometry](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/held-wrist.png)

[Figure PDFs](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/figures/) · [Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/bag/metadata.yaml)

### 6.4 Friction compensation with a vertical tool axis

This case uses the same vertical wrist, horizontal table, $\mu=0.4$, $\gamma=0.4$ and 80 mm trajectory. The simulation contact plugin provides the base-frame force components $F_x,F_z$ through the HFS hardware. This case uses the analytic X/Z magnitude $f=\sqrt{F_x^2+F_z^2}$ as feedback $f_m$ in both the compression command and parameter update. In this section $F_z$ denotes the true normal reaction, while $f$ denotes the planar resultant. The reference $f_d=3\,\mathrm{N}$ applies to the resultant.

The compensator predicts only the X component of friction. Let $J_{C,x}$ be the X row of the contact-point Jacobian and $r=12.5\,\mathrm{mm}$ be the sphere radius, the distance from the sphere center to the contact point. The contact-point velocity along X is $v_{C,x}=\dot p_1-r\omega_y$. The predictor integrates the elastic sticking force at each controller step and clips it to the Coulomb interval based on the physical normal component,

$$
\widehat F_{t,x}^{+}=\operatorname{clip}\left(
   \widehat F_{t,x}-k_t\Delta t\,v_{C,x},\,-\mu F_z,\,\mu F_z
\right).
$$

The active joints receive additive torque $-J_{C,x,a}^T\widehat F_{t,x}^{+}$, where $a$ selects joints 2 and 4. Mapping at the sphere contact point accounts for the lever arm between the sphere center and the table. In the reduced estimator equation, the compensation command and corresponding predicted external load cancel algebraically. The feedback scalar remains the analytic resultant. [Contact plugin](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [IAC1E2 controller](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

#### 6.4.1 Reproduce the run

Use the common bag procedure with this launch command. Set `gui:=true` to leave Gazebo open after tracking.

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-friction-compensated-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  friction_compensation:=true adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

After recording, run `python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"` to verify the feedback and generate the curves.

#### 6.4.2 Results

The run reached `complete` at 40.4 s and all seven effort commands reached zero. Contact persisted throughout tracking, with 36.2 s of slip and a minimum normal reaction of 2.76 N. The maximum shaft tilt during slip was 0.0348°. The telemetry checks confirmed that $f_m$ equals the X/Z magnitude at every tracking sample and that the compensation stays within $\mu F_z$.

| Metric | Measurement |
| --- | ---: |
| X travel and final $e_{p,1}$ | 80.0 mm and +0.0195 mm |
| Tangential position RMSE | 0.481 mm |
| Mean feedback $f_m$ and RMSE against $f_d$ | 3.11 N and 0.118 N |
| Mean settled normal reaction $F_z$ | 2.90 N |
| Median X friction during slip | −1.16 N |
| Peak X compensation force | 1.16 N |
| RMS of $F_{t,x}-\widehat F_{t,x}$ during tracking | $9.86\times10^{-5}$ N |
| Initial and final effective angle $\bar\theta$ | 4.97° and −0.00900° |
| Time to enter and remain within 0.1° of the true angle | 3.27 s after the first confirmed-contact sample |

The uncompensated vertical-wrist run with estimated X/Z magnitude feedback ended at 22.0°. The compensated run combines a horizontal load correction with analytic X/Z magnitude feedback. Its final estimate is close to the true horizontal table angle of 0°. The physical sliding friction remains about 1.16 N in magnitude.

![Compensated IAC1E2 tracking summary](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated/tracking-summary.png)

![Horizontal friction compensation and the remaining X force](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated/friction-compensation.png)

[Tracking summary PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/tracking-summary.pdf) · [Friction compensation PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/friction-compensation.pdf) · [Position and velocity PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/tracking.pdf) · [Contact force and task command PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/force-and-wrench.pdf) · [Wrist PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/vertical-wrist.pdf) · [Joint positions and velocities PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/joints.pdf) · [Joint torques PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/effort.pdf)

[Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/bag/metadata.yaml)

#### 6.4.3 Friction compensation using the effective angle

This run retains the vertical wrist, horizontal Gazebo table, $\mu=0.4$, $\gamma=0.4$, and analytic X/Z resultant feedback. The compensator uses the effective angle $\bar\theta$ from the previous control step for its geometry. In the base X/Z plane it sets $\bar T=(\cos\bar\theta,\sin\bar\theta)^T$ and $\bar n=(-\sin\bar\theta,\cos\bar\theta)^T$. The estimated sphere contact point is $p-r\bar n$. The Coulomb limit uses the projected normal load $\widehat f_n=\max(0,\bar n^T[F_x\;F_z]^T)$.

The speed along the estimated tangent is $\bar T^T\dot p-r\omega_y$. At each step the predictor projects the previous elastic force onto the new tangent, integrates the sticking force and clips it to $\pm\mu\widehat f_n$. The compensation torque uses the resulting force at the estimated contact point. Using the previous step's angle lets the current compensation be evaluated before the estimator advances. The actual plane remains horizontal, and the vertical wrist controller still points the shaft toward base $-Z$.

To reproduce, use the common recording procedure with the following launch command. Set `gui:=true` for a run that leaves Gazebo open.

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-estimated-friction-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  friction_compensation:=estimated adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

Run the same IAC1E2 analysis script on the recorded directory.

The run reached `complete` at 40.4 s, and all seven effort commands reached zero. The sphere traveled 80.0 mm, with 36.2 s of slip. The robot, world, and controller settings matched the fixed-geometry trial apart from the geometry selector. The recorded force feedback equals the analytic X/Z magnitude, and the compensation stays within the Coulomb limit computed from the estimated normal.

| Metric | Fixed geometry | Estimated geometry |
| --- | ---: | ---: |
| Final effective angle | −0.00900° | −0.00785° |
| Time to enter and remain within 0.1° of the true angle | 3.27 s | 3.82 s |
| RMS remaining X force | $9.86\times10^{-5}$ N | $8.02\times10^{-4}$ N |
| Tangential position RMSE | 0.481 mm | 0.481 mm |
| Mean settled normal reaction $F_z$ | 2.90 N | 2.90 N |

The time origin for the angle threshold is the first confirmed-contact sample. The X force residual adds the actual X contact force and the base X projection of the compensating force. The rotating estimated direction introduced a peak compensating Z component of 0.0423 N. In this horizontal-table trial, using the estimated geometry delayed entry into the angle error band, and both final estimates were within 0.01° of the true angle.

![IAC1E2 tracking with estimated compensation geometry](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated-estimated/tracking-summary.png)

![Base X projection of the compensation and the remaining X force](../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated-estimated/friction-compensation.png)

[Tracking summary PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/tracking-summary.pdf) · [Friction compensation PDF](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/friction-compensation.pdf) · [Other figures](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/) · [Validation metrics](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/validation.json) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/contact.csv) · [Controller CSV](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/iac1e2_tracking.csv) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/bag/metadata.yaml)
