# FR3 IAC1 tracking experiment alignment plan

[English](experiment-alignment.md) | [简体中文](zh-cn/experiment-alignment.md)

**Status: Gazebo model complete, contact tracking planned.** The alignment uses the hardware log `020.csv` and its accompanying `cartesian_iac1_tracking_control.conf`. The proposed Gazebo run covers free-space contact seeking and tracking after confirmation. The command is **4 N of compression and +100 mm along base X over a 10 s quintic trajectory, followed by a 2 s hold**. The contact-control experiment remains an implementation plan.

## Launch entry point

Use the existing [IAC1E2 spherical-tool case](iac1e2-fr3-20deg.md) to preview the Gazebo interface and logging. That case starts with a contact preload.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1e2_sphere_gui_manual"
```

The [exp020 Gazebo model](iac1-tracking-exp020-model.md) is available for inspecting the software EE, sphere center, and table at the first recorded pose. The full contact-control experiment follows the implementation plan below.

## Robot, tool, and table

| Item | Alignment setting |
| --- | --- |
| Initial posture | Initialize at rest from the seven joint angles in the first row of `020.csv`, with zero contact preload. The largest difference from the accompanying configuration's approach posture is $2.25\times10^{-4}$ rad. |
| Table | **165 mm** above the base-frame origin. The first model uses a horizontal plane with base +Z normal. Tilt, extent, and friction remain to be characterized. |
| Tool assembly | About **63 mm** from flange face to tool stop, and **180 mm** total tool length. Model the tip as a **15 mm** diameter rigid sphere with a **7.5 mm** radius. The sphere center is **235.5 mm** along flange +Z, and its farthest point is about **243 mm** from the flange face. |
| Software EE | Preserve the **103.4 mm** translation along flange +Z for pose, velocity, the task Jacobian, and control. The sphere center lies **132.1 mm** farther along flange +Z. Each point is defined in the flange frame. |
| Payload and compliance | Use a RobotState snapshot from the same assembly and tool measurements to obtain the combined mass, center of mass, and inertia where available. Contact compliance and friction remain to be characterized. For the initial numerical checkout, use the existing frictionless unilateral contact law with provisional normal stiffness $10^6$ N/m and damping $10^3$ N·s/m. Label these simulation assumptions in the run manifest. |

Let $p_F$ and $R_F$ be the flange position and rotation in base axes, and let $e_z=[0,0,1]^T$. The model preserves the supplied precision of the offsets:

$$
p_{EE}=p_F+0.1034 R_F e_z,\qquad
p_b=p_F+0.2355 R_F e_z,\qquad
g=p_{b,z}-0.0075-0.165.
$$

The gap $g$ is positive above the table. The contact plugin uses sphere-center position and velocity. The horizontal plane's normal force has a line of action through the sphere center. The backend transforms the physical wrench to the stiffness frame K reference point and estimates force feedback using the model with the software EE and the configured load. When available, verify the hardware `F_T_EE`, `EE_T_K`, and load fields before the comparison run.

## exp020 control sequence

| Item | Setting extracted from the attachments |
| --- | --- |
| Control mode | `cartesian_iac1_tracking_control`. Joints 2 and 4 control software EE motion along X and contact force in the X/Z plane. Individual PD loops hold joints 1, 3, 5, 6, and 7 at their starting angles. |
| Contact seeking | Start from the approach posture with the wrench tare captured, then start the 2 s force ramp. Confirm contact when the tared base-frame $F_z$ reaches 0.5 N for 30 ms. The search limit is 4 s or 10 mm of software EE displacement in X/Z. |
| References after contact | Latch the software EE's X position at confirmation and start the quintic trajectory. Command $\Delta x=+0.100$ m and 4 N for a nominal 12 s after confirmation. Force control governs Z. The recorded `z_ref_m` can locate the EE height at contact confirmation. |
| Gains | X acceleration feedback uses $k_p=100$ and $k_v=10$. The proportional force gain is 0.2 and the integral term is zero. The IAC1 adaptation gain is 0.4. The nominal angle and initial effective angle are both 0°. |
| Runtime limits | The effective-angle offset limit is 25°, with active and held joint excursions of 0.30 and 0.08 rad. X/Z speed limits are each 0.5 m/s, and Z travel is limited to 20 mm. The force command is limited to 10 N, the measured magnitude to 12 N, and the contact-loss threshold is 0.25 N. Retain the joint-position, torque, torque-rate, Jacobian, and acceleration limits in the supplied configuration. |

After contact, the feedback magnitude is $f_m=\sqrt{F_x^2+F_z^2}$ from the tared wrench. The compression command is $u_f=\operatorname{clip}(4+0.2(4-f_m),0,10)$, which matches every confirmed-contact sample in `020.csv`. The task force combines the reduced X motion term with $-\bar n u_f$ along the estimated normal; the two-joint Jacobian at the software EE maps it to joint torque. The estimator uses the commanded compression $u_f$ with the hardware implementation's momentum correction and directional model derivatives. The Gazebo backend compensates gravity for the configured load once and logs physical contact force, tared estimated force, and delivered commands.

The attached configuration supplies the initial posture, gains, and limits. The current experiment repository has since diverged in its default configuration and tracking log format. The version of the binary that produced the recording remains to be confirmed. [Hardware control flow and logging](https://github.com/zichen929/contact-control-franka/blob/88e700af26bb762ad9819224263d5256cdd3b376/src/cartesian_force_program.cpp) · [IAC1 trajectory and estimator](https://github.com/zichen929/contact-control-franka/blob/88e700af26bb762ad9819224263d5256cdd3b376/src/iac1_control.h)

## Static checks and hardware comparison window

The seven recorded joint angles and the FR3 flange kinematics give both tool points. The reconstructed software EE X/Z differs from the log by at most **0.090 μm**, confirming the translation for position alignment in this run.

| Time | Software EE $(x,z)$ (m) | Sphere-center height (mm) | Sphere gap (mm) |
| --- | --- | ---: | ---: |
| First sample, 0 s | $(0.553,\ 0.307)$ | 175 | +2.14 |
| First confirmed contact, 0.167 s | $(0.552,\ 0.304)$ | 172 | −0.118 |

A negative gap denotes geometric overlap in the rigid-sphere reconstruction. The initial gap follows from the supplied dimensions and recorded posture. Log the geometric first touch and the controller's contact confirmation as separate events.

The log contains 1906 samples at 1 ms intervals. Its last sample is at **1.905 s**, or **1.74 s** after confirmation. The estimated planar force peaks at **9.21 N** and ends at **5.95 N**. The final effective angle is **24.94°**, about **0.0575°** below the 25° limit. The hardware console would establish the stop reason. Align the hardware and simulator at contact confirmation and compare software EE X/Z, force, effective angle, and seven-joint response over the recorded 1.74 s.

A separate inverse-kinematics check sampled the full 100 mm software EE path at 1001 points with the five held joints fixed to their angles at confirmation and the sphere tangent to the table. The peak excursions of joints 2 and 4 relative to the first sample were **0.261 and 0.324 rad**. Joint 4 reached its **0.30 rad** limit at about **93 mm**. This is a kinematic finding under perfect reference tracking. Retain the 100 mm command and original limits in the main run and report which guard is triggered or when the run completes.

## Implementation and validation after approval

1. Add an independent case in the project package using the [existing spherical-tool model and physics clock](sphere-tool.md). Generate a dedicated long-tool model, software EE transform, and table configuration. Check clearances between the table and the sphere, stem, flange, and gripper. Identify any approximate gripper envelope in the clearance report.
2. Implement the exp020 contact search, confirmation, trajectory, controller, and runtime guards. Build and check force, Jacobian, torque, and estimator behavior at fixed states. Log physical contact and controller feedback. Use a 50 μs physics step, repeat at 25 μs, and use a 1 ms control period.
3. Compare contact time, peak force, X error, effective angle, and joint response during the hardware window. Report the later simulation interval with its stop reason, guard values, and differences between physics steps. Preserve source configuration, log version, and contact parameters.
4. Preserve CSVs, generated models, and validation records. Plot position, velocity, force, control inputs, joint torque, joint velocity, joint position, contact gap, and adaptive parameters. Use LaTeX labels and IEEE TCST figure formatting, and update the bilingual results documentation and README.

[Review handoff and attachment checksums](../handoff/1125-2-fr3-iac1-tracking-alignment/PROGRESS.md)
