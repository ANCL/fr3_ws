# HFS Cartesian hybrid friction comparison with Run 04

[English](gazebo-fr3-hfs-hybrid-run04-friction.md) | [简体中文](zh-cn/gazebo-fr3-hfs-hybrid-run04-friction.md)

The paired HFS simulations use the same Run 04 starting state, 100 mm X trajectory and 3 N force reference. The two values of the analytic ball-on-table friction coefficient are 0 and 0.24. The latter comes from the torque-based estimate from Run 04, which also supplies the hardware comparison trace. [Hardware recording](../../data/hybrid_run_04_0/hybrid_run_04_0.mcap)

## Quick start

Run from the built workspace. The robot finishes the motion, holds briefly and unloads. Gazebo stays open until the window is closed or the launch is stopped.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py case:=run04 gui:=true \
  friction_mu:=0.24 output_dir:="$PWD/results/hfs-hybrid-run04-friction-gui"
```

## Model, interfaces and control

| Item | Matched settings |
| --- | --- |
| Robot and tool | Seven-axis FR3, Franka Hand, fixed 25 mm sphere, and the standard HFS software end-effector frame. |
| Initial pose and table | Median of six joint-state samples in the last 0.200 s before the force ramp. The horizontal table height is about 176 mm, estimated from the reconstructed sphere bottom at the first 0.500 N force crossing in Run 04. Both simulations start with 3.53 mm clearance. |
| References | 3 N compression with 0.100 s loading and unloading ramps. The quintic X motion spans 100 mm over 40 s and holds for 1 s. |
| Contact | Analytic sphere-on-plane contact with the standard HFS normal stiffness and damping. The friction model uses elastic stick and limits the tangential force to `friction_mu` times the normal reaction. |
| Simulation rates | ROS 2 Jazzy, Gazebo Harmonic, 50 µs physics step, and 5 kHz controller manager setting. |

The same Cartesian hybrid plugin controls both runs. The telemetry records the software end-effector X/Z position and velocity, tared base-frame Z force estimate, and X/Z control commands. Physical normal reaction and tangential friction come from the simulation contact CSV. The Run 04 bag contains the same controller telemetry fields and joint states. [HFS scene](../models/gazebo-fr3-hfs.md) · [Hybrid controller](gazebo-fr3-hfs-cartesian-hybrid.md) · [Contact plugin](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## Configuration and recording

The [case YAML](../../src/fr3_hmfc/config/cartesian-hybrid-hfs-run04.yaml) sets travel and force ramp time. The [initial state JSON](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_hybrid_run04_initial.json) stores the pose, table height and source checksum. The [launch file](../../src/fr3_hmfc/launch/cartesian-hybrid-hfs.launch.py) passes the friction coefficient to the analytic contact scene.

To record a repeat, use a fresh root directory and two terminals with the simulation environment loaded. Start the launch with `gui:=false auto_activate:=false`. In the second terminal, use the same output directory and start recording before activating the controller.

```bash
ros2 bag record --use-sim-time --storage mcap -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_controller/force_tracking
```

In another terminal, spawn the controller inactive, wait for the bag recorder to subscribe to both topics, and activate it.

```bash
ros2 run controller_manager spawner cartesian_hybrid_controller --inactive
ros2 control set_controller_state cartesian_hybrid_controller active
```

Record through `complete` and stop the recorder and launch. Repeat with `friction_mu:=0` and `friction_mu:=0.24`, with output directories named `mu000` and `mu024` under the selected root. Run the comparison from the workspace root.

```bash
python3 scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py results/hfs-hybrid-run04-friction
```

## Validation and results

Both runs reached `complete` at 41.1 s after the force ramp began, and commanded joint torques returned to zero. The generated scene, controller parameters and initial state match between runs. The friction coefficient is the sole model parameter varied. The contact log confirms nonzero tangential force and sliding at 0.24 and verifies the Coulomb force limit.

The comparison uses the onset of each recorded force ramp as time zero. X and Z positions are expressed as displacements from each run's software end-effector position at that time. Simulated feedback is interpolated at Run 04 telemetry timestamps. The table gives RMSE against that hardware telemetry.

| Signal | Full run, $\mu=0$ | Full run, $\mu=0.24$ | 5–35 s, $\mu=0$ | 5–35 s, $\mu=0.24$ |
| --- | ---: | ---: | ---: | ---: |
| X displacement (mm) | 1.54 | 1.32 | 1.59 | 1.36 |
| Z displacement (mm) | 0.271 | 0.271 | 0.259 | 0.258 |
| X velocity (mm/s) | 1.43 | 1.29 | 1.22 | 1.22 |
| Z velocity (mm/s) | 1.09 | 1.12 | 0.627 | 0.627 |
| Z force estimate (N) | 0.844 | 0.888 | 0.466 | 0.550 |

With friction, X displacement RMSE dropped by 14.6%. At 40 s, the measured travel was 98.2 mm on the FR3, 100 mm with zero friction and 99.7 mm with friction. The full-run X velocity RMSE fell by 9.99%, while the sliding-window velocity errors were essentially identical. The sampled peak X speeds in the first second were 31.5 mm/s on the FR3, 37.4 mm/s with zero friction and 26.6 mm/s with friction.

The force estimate moved farther from the FR3 trace in both windows. During 5–35 s, its mean was 2.73 N on the FR3, 3.00 N with zero friction and 3.13 N with friction. The sampled first-second peaks were 9.76 N, 8.53 N and 7.32 N, respectively. These are peaks in the controller feedback at roughly 20 ms intervals.

The median simulated X friction force was −0.751 N in the sliding window. The median positive X control command increased from 0.00138 N to 0.784 N, compared with 4.90 N on the FR3. Run 04 records the X control command and the Z force estimate. The X contact force is available from the simulation contact logger.

### Quasi-static normal-force increase

Let $J_E$ and $J_C$ be the base-frame X–Z translational Jacobians of the software end effector and the sphere contact point, restricted to the columns for joints 2 and 4. The contact-point velocity uses the sphere-center twist with the linear correction $\boldsymbol{\omega}\times(-R\mathbf e_z)$, where $R$ is the sphere radius. The normal force acts along a line through the sphere center, so its moment is the same whether evaluated at the center or the contact point. The friction force acts at the contact point. [Controller effort mapping](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp#L634) · [Contact force and moment](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp#L99)

With gravity compensated, approximate the sliding-phase balance by retaining the commanded and contact torques on the two active joints. For the command $u=[u_x,u_z]^{\mathsf T}$ and the environment-on-robot force $f=[F_{t,x},F_n]^{\mathsf T}$,

$$
J_E^{\mathsf T}u+J_C^{\mathsf T}f\simeq 0,
\qquad
A=J_C^{-\mathsf T}J_E^{\mathsf T},
\qquad
F_{n,\mathrm{qs}}=A_{22}F_d-A_{21}u_x .
$$

Both Z force feedback gains are zero, and the sliding-phase feedforward command is $u_z=-F_d$ with $F_d=3\,\mathrm N$. Because $J_E$ and $J_C$ refer to different points, the X command contributes to the normal-force balance. The median of $-A_{21}$ was 0.157 in both runs. The additional X command of about 0.783 N therefore accounts for about 0.123 N of additional normal force.

For each run, the two Jacobians were recomputed from the seven logged joint positions interpolated to the Run 04 telemetry timestamps in 5–35 s. The quasi-static prediction used the X and Z commands interpolated at the same timestamps. The mean predicted increase is 0.124 N, matching the increase from the mean physical normal forces in the two simulation contact logs to three significant figures. [Zero-friction contact log](../../results/hfs-hybrid-run04-friction/mu000/contact.csv) · [Friction contact log](../../results/hfs-hybrid-run04-friction/mu024/contact.csv)

| Normal force, 5–35 s | $\mu=0$ (N) | $\mu=0.24$ (N) | Increase (N) |
| --- | ---: | ---: | ---: |
| Quasi-static prediction | 3.01 | 3.13 | 0.124 |
| Analytic contact log | 3.01 | 3.13 | 0.124 |

![Software end-effector motion and X tracking error](./zh-cn/assets/run04/mu000-mu024-motion.png)

![Z force estimate, X/Z force commands, and simulated tangential contact force](./zh-cn/assets/run04/mu000-mu024-force.png)

### Force plot panels

| Top to bottom | Signal | Meaning |
| --- | --- | --- |
| First | $\hat F_z$ | Tared external force estimate along base-frame Z, positive for upward force on the sphere. The dotted black line is the positive compression reference $F_d(t)$. |
| Second | $u_x$ | Controller force command along base-frame X at the software end effector, used for X trajectory tracking. |
| Third | $u_z$ | Controller force command along base-frame Z at the software end effector, negative during downward compression. |
| Fourth | $F_{t,x}$ | X component of the table's friction force at the sphere contact point, from the analytic simulation contact log. This panel contains simulation curves only. |

The first-second detail also shows $\hat F_z$ in its top panel, followed by the software end-effector velocities along X and Z. The analytic normal reaction $F_n$ is recorded in the `force_N` column of the contact CSV.

Motion [PNG](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-motion.png) · [PDF](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-motion.pdf) ｜ Forces and commands [PNG](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-force.png) · [PDF](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-force.pdf) ｜ [First-second detail PDF](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-impact.pdf)

[Joint position](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-position.pdf) · [Joint velocity](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-speed.pdf) · [Joint torque](../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-effort.pdf)

[Comparison metrics](../../results/hfs-hybrid-run04-friction/comparison.json) · [Analysis script](../../scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py) · [Zero-friction MCAP](../../results/hfs-hybrid-run04-friction/mu000/bag/bag_0.mcap) · [Friction MCAP](../../results/hfs-hybrid-run04-friction/mu024/bag/bag_0.mcap) · [Zero-friction contact CSV](../../results/hfs-hybrid-run04-friction/mu000/contact.csv) · [Friction contact CSV](../../results/hfs-hybrid-run04-friction/mu024/contact.csv)

## Higher friction coefficient of 0.46

The additional run uses the same `case:=run04` pose, table, 100 mm trajectory, 3 N force reference and controller settings. Set `friction_mu:=0.46` and record it in a `mu046` directory alongside `mu000` and `mu024`, following the recording procedure above. The original Run 04 MCAP serves as the hardware reference for all three simulations.

```bash
python3 scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py \
  results/hfs-hybrid-run04-friction --include-mu046
```

This command writes `comparison-with-mu046.json` and the four-trace figures in `figures-with-mu046/` under the selected results directory.

The 0.46 run reached `complete` at 41.1 s and its commanded joint torques returned to zero. All three generated models, worlds and controller settings match after accounting for the friction coefficient and output paths. The comparison uses the same force-ramp time origin and Run 04 sampling times. Two earlier attempts ended in `invalid_state` near gaps in the joint-state timestamps. The completed run moved the controller status queries to after recording.

| RMSE against Run 04 | $\mu=0$ | $\mu=0.24$ | $\mu=0.46$ |
| --- | ---: | ---: | ---: |
| X displacement, full run (mm) | 1.54 | 1.32 | 1.10 |
| X displacement, 5–35 s (mm) | 1.59 | 1.36 | 1.13 |
| X velocity, full run (mm/s) | 1.43 | 1.29 | 1.34 |
| X velocity, 5–35 s (mm/s) | 1.22 | 1.22 | 1.22 |
| Z force estimate, full run (N) | 0.844 | 0.888 | 0.949 |
| Z force estimate, 5–35 s (N) | 0.466 | 0.550 | 0.647 |

Raising the coefficient from 0.24 to 0.46 reduced X displacement RMSE by 0.219 mm (16.6%) over the full run and by 0.230 mm over 5–35 s. The new 40 s travel was 99.5 mm, compared with 98.2 mm on the FR3. Full-run X velocity RMSE increased by 0.0489 mm/s relative to 0.24 and remained 0.0945 mm/s below the zero-friction value. The sliding-window velocity errors were nearly identical across all three simulations.

From 0.24 to 0.46, Z force RMSE increased by 0.0607 N over the full run and 0.0970 N over 5–35 s. Relative to zero friction, the increases were 0.105 N and 0.181 N. The simulated mean force estimate during 5–35 s rose from 3.00 N to 3.13 N and 3.25 N, while the Run 04 mean was 2.73 N. In the same window, the mean signed force error at the Run 04 sample times rose from +0.279 N to +0.404 N and +0.527 N.

![X and Z motion for the three friction coefficients and Run 04](./zh-cn/assets/run04/mu000-mu024-mu046-motion.png)

![Z force estimate, X/Z force commands, and simulated tangential contact force for the three friction coefficients and Run 04](./zh-cn/assets/run04/mu000-mu024-mu046-force.png)

From top to bottom, the force figure shows the Z external force estimate $\hat F_z$, the X force command $u_x$, the Z force command $u_z$, and the simulated X friction force $F_{t,x}$. The first-second detail shows $\hat F_z$, $v_x$, and $v_z$, in that order.

Motion [PNG](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-motion.png) · [PDF](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-motion.pdf) ｜ Forces and commands [PNG](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-force.png) · [PDF](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-force.pdf) ｜ [First-second detail PDF](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-impact.pdf)

[Joint position](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-position.pdf) · [Joint velocity](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-speed.pdf) · [Joint torque](../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-effort.pdf)

[Four-run metrics](../../results/hfs-hybrid-run04-friction/comparison-with-mu046.json) · [0.46 MCAP](../../results/hfs-hybrid-run04-friction/mu046/bag/bag_0.mcap) · [0.46 contact log](../../results/hfs-hybrid-run04-friction/mu046/contact.csv)
