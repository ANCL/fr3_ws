# FIC2A3 with the FR3 spherical tool

[English](fic2a3-fr3-20deg.md) | [简体中文](zh-cn/fic2a3-fr3-20deg.md)

FIC2A3 tracks a displacement along the contact plane, a tool pitch relative to that plane, and a normal force. The experiment uses the known horizontal plane, preloaded initial configuration, and 36 s translation from the FIC1 `fr3_20deg` spherical-tool case. In this scenario name, −20° refers to the initial angle estimate in IAC1. [FIC1 spherical-tool experiment](sphere-tool.md) · [FIC2A3 derivation](../../../obsidian-vault/projects/tcst26/TCST26A3.md)

## Quick start

From the built workspace, run the trajectory and keep the Gazebo window open at the final reference.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic2a3-sphere.launch.py gui:=true output_dir:="$PWD/results/fic2a3_gui_manual"
```

The tool turns toward the plane while the sphere stays in contact. Use a fresh output directory and press `Ctrl+C` to stop. [Workspace build script](../../scripts/build.sh)

In the GUI check, Gazebo remained open at simulation time 40.1 s, after the controller had finished recording. [GUI verification](../../results/fic2a3_fr3_20deg/gui_check/fic2a3_gui_after_completion.json)

## Running and output

The verified environment uses ROS 2 Jazzy, Gazebo Harmonic, franka_ros2 3.6.1, franka_description 2.9.0 and libfranka 0.20.5. The default physics step is 50 μs. The controller and CSV sampling both use 1 ms intervals. The batch runner uses a separate ROS domain and Gazebo partition and closes the processes after recording 36 s.

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --fic2a3 --output results/fic2a3_fr3_20deg/repeat
python3 scripts/fic1_run.py --fic2a3 --physics-step 0.000025 --output results/fic2a3_fr3_20deg/repeat_half
python3 scripts/fic2a3_verify.py --run results/fic2a3_fr3_20deg/repeat --half-step results/fic2a3_fr3_20deg/repeat_half
python3 scripts/fic1_sphere_plot.py --fic2a3 --run results/fic2a3_fr3_20deg/repeat --figures results/fic2a3_fr3_20deg/repeat_figures
```

The controller CSV contains sphere-center position and velocity, pitch and pitch rate, references, acceleration and force commands, joint states and torques. The contact CSV records the applied reaction and physics-step extrema. Each run also saves the generated URDF, world, controller YAML and exact configuration. [Main controller data](../../results/fic2a3_fr3_20deg/final/fic2a3_controller.csv) · [Main contact data](../../results/fic2a3_fr3_20deg/final/fic2a3_contact.csv) · [Main configuration](../../results/fic2a3_fr3_20deg/final/fic2a3_run_config.json)

## Robot, tool and environment

| Item | Implementation |
| --- | --- |
| Arm | FR3 without a gripper |
| Tool | Rigid 20 mm radius sphere, center 80 mm along flange-local $+Z$, combined stem and sphere mass 0.150 kg |
| Contact geometry | Plane at base $z=0.200$ m, outward normal $n=e_z$, tangent $T=e_x$, surface origin $p_0=[0.450,0,0.200]^T$ m |
| Initial condition | Stationary FIC1 sphere configuration at $x=0.450$ m, 9.98 N preload and approximately −132° tool pitch |
| Target | 10 N normal reaction, 0.200 m tangential reference travel and a tool axis directed into the plane |

The physical URDF and the controller's loaded `RobotState` model carry the same tool inertia. Gazebo integrates the robot and rigid tool. [Tool geometry and load](sphere-tool.md#robot-tool-and-environment)

## Sphere–plane contact

The contact plugin applies the frictionless reaction $fn$ through the sphere center and shifts its wrench to link 7. With compression $\delta=z_s+r-p_z$, it applies $f=\max(0,k\delta-d\dot p_z)$ for $\delta>0$, and zero otherwise. The stiffness is $10^6$ N/m and the damping is $10^3$ N s/m. Without tangential friction, rotation and translation along the plane are independent motion coordinates. The plotted force band uses the physics-step extrema from each logging interval. [Sphere–plane contact implementation](sphere-tool.md#sphereplane-contact)

## Interfaces and FIC2A3 control

The controller reads seven joint positions, velocities and efforts and the synchronized `fr3/robot_time`, `fr3/robot_model` and `fr3/robot_state`. It writes seven effort commands through ros2_control. The Franka Gazebo backend adds gravity from the physical URDF once. `/joint_states`, `/tf`, `/tf_static` and `/clock` supply visualization and simulation timing. The adapter's filtered external wrench is logged in the base frame at the sphere center.

The intrinsic quintic goes from $x_{t,d}=0.100$ m to $0.300$ m in 36 s. The controller converts it using $p_d=p_0+rn+Tx_{t,d}$, $\dot p_d=T\dot x_{t,d}$ and $\ddot p_d=T\ddot x_{t,d}$. The pitch reference is $\psi_d=\theta_s+\psi_{s,d}=-90^\circ$, where $\theta_s=0$ and $\psi_{s,d}=-90^\circ$. Pitch is the angle of flange-local $+Z$ projected onto the base $X/Z$ plane. For the recorded poses that angle stays on a single continuous branch.

The velocity map $A$ covers sphere-center $X/Z$, tool pitch and joints 1, 3, 5 and 7. The controller uses the pitch Jacobian and its acceleration bias along with the translational terms for the loaded arm. After the 1 s smooth transition from preload, its gravity-free command is

$$
\tau_c=C\dot q+MA^{-1}(u-\dot A\dot q)-J_c^T n f_d.
$$

The translation and pitch components of $u$ use reference acceleration plus proportional and derivative feedback, both with gains 25 and 22. Held-joint gains are 100 and 20. The force channel uses $k_f=0$. The translational servo also corrects normal position and velocity error caused by the compliant contact model. This realization retains the full inertia couplings of the seven-coordinate map. [Control implementation](../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) · [Pitch kinematics](../../src/fr3_hmfc/include/fr3_hmfc/fic2a3_task.hpp)

## Configuration and build

| Source | Purpose |
| --- | --- |
| [FIC2A3 launch](../../src/fr3_hmfc/launch/cartesian-fic2a3-sphere.launch.py) | Scenario entry, GUI, output path and physics step |
| [Shared Gazebo setup](../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py) | Preload inverse kinematics, controller setup and Gazebo world |
| [Parameters](../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml) and [tool Xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | Baseline case and physical tool |
| [Controller plugin](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) | Startup blending, limits, recording and completion |
| [Verifier](../../scripts/fic2a3_verify.py) and [plotter](../../scripts/fic1_sphere_plot.py) | Acceptance reports, LaTeX plots and measured-state replay |

Restart to apply launch or model changes. After changing C++, rebuild the package and source the workspace again.

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## Validation and results

Each run recorded 36,001 synchronized controller samples. Both passed the 9.5–10.5 N contact-force bounds, positive stem and distal-mesh clearance checks, and the position, speed, torque and slew limits for all seven joints. The verifier independently reconstructs the pitch from the generated robot model, checks the intrinsic reference conversion, and tests the pitch error and rate after 8 s against 1 mrad and 1 mrad/s, respectively.

| Metric | 50 μs main run | 25 μs check |
| --- | ---: | ---: |
| Minimum / maximum reaction (N) | 9.73 / 10.1 | 9.85 / 10.0 |
| Maximum Cartesian position error from 8 s (μm) | 26.2 | 26.2 |
| Maximum Cartesian velocity error from 8 s (μm/s) | 12.5 | 12.5 |
| Final tangential / Cartesian position error (μm) | 11.6 / 15.3 | 11.6 / 15.3 |
| Maximum pitch error from 8 s (rad) | $1.46\times10^{-4}$ | $1.46\times10^{-4}$ |
| Final pitch error (rad) | $5.88\times10^{-5}$ | $5.88\times10^{-5}$ |
| Maximum sphere compression / separation (μm) | 10.0 / 0 | 10.0 / 0 |
| Minimum flange / stem clearance (mm) | 79.6 / 22.1 | 79.6 / 22.1 |
| Continuous distal mesh clearance lower bound (mm) | 35.6 | 35.6 |
| Maximum held-joint deviation (rad) | $2.76\times10^{-4}$ | $2.84\times10^{-4}$ |
| Minimum task-map singular value | 0.107 | 0.107 |
| Limited samples | 0 | 0 |

Halving the physics step changed sphere-center position by at most 2.28 μm and pitch by at most $1.29\times10^{-5}$ rad. The reported distal clearance combines the per-sample heights of official collision-mesh vertices with a conservative between-sample motion bound. [Main validation](../../results/fic2a3_fr3_20deg/final/fic2a3_validation.json) · [Half-step validation](../../results/fic2a3_fr3_20deg/half_step/fic2a3_validation.json) · [Step comparison](../../results/fic2a3_fr3_20deg/fic2a3_step_comparison.json) · [Source and data hashes](../../results/fic2a3_fr3_20deg/fic2a3_provenance.json)

The Release build, controller lifecycle regression and loaded-tool fixture passed. Independent directional differences on 50 loaded states verified the pitch Jacobian and acceleration bias to $6.99\times10^{-12}$ rad/s and $1.06\times10^{-9}$ rad/s². [Model and controller fixture](../../results/fic2a3_fr3_20deg/fic2a3_model_contract.log)

## Result previews

![Sphere-center position tracking](../figures/fic2a3_fr3_20deg/fic2a3_position.png)

![Tool pitch and pitch-rate tracking](../figures/fic2a3_fr3_20deg/fic2a3_pitch.png)

![Contact force and estimate](../figures/fic2a3_fr3_20deg/fic2a3_contact_force.png)

The measured-state replay reconstructs all seven joints and the tool from the main run. [Replay](../figures/fic2a3_fr3_20deg/fic2a3_motion.gif) · [Scene at 18 s](../figures/fic2a3_fr3_20deg/fic2a3_scene.png) · [Media verification](../figures/fic2a3_fr3_20deg/fic2a3_media_validation.json)

| Quantity | Preview | Vector figure |
| --- | --- | --- |
| Position tracking | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_position.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_position.pdf) |
| Velocity tracking | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_velocity.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_velocity.pdf) |
| Pitch and pitch rate | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_pitch.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_pitch.pdf) |
| Contact force and estimate | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_contact_force.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_contact_force.pdf) |
| Acceleration input | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_control_input.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_control_input.pdf) |
| Joint torque | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_joint_torque.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_joint_torque.pdf) |
| Joint velocity | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_joint_velocity.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_joint_velocity.pdf) |
| Joint position | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_joint_position.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_joint_position.pdf) |
| Held joints and task mapping | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_posture.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_posture.pdf) |
| Compression and clearance | [PNG](../figures/fic2a3_fr3_20deg/fic2a3_clearance.png) | [PDF](../figures/fic2a3_fr3_20deg/fic2a3_clearance.pdf) |

Plots use LaTeX text, 3.50 in single-column or 7.16 in double-column widths and vector PDF output. [Task handoff](../handoff/1124-1-fic2a3-fr3-gazebo/PROGRESS.md)
