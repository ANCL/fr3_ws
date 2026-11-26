# FIC1: FR3 rigid spherical tool and plane contact

[English](sphere-tool.md) | [简体中文](zh-cn/sphere-tool.md)

This experiment extends the [FIC1 hardware interface](../fic1-offline-hardware.md) with a rigid flange-mounted sphere and stem. The tool geometry was reviewed and approved before contact implementation. The same `Fic1Controller` controls the ball center in base $X/Z$ while five joint coordinates maintain posture. The plane is horizontal at $z=0.200$ m; its reaction on the tool points along base $+Z$.

## Quick start

From the built workspace, run the trajectory and keep Gazebo open afterwards:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic1-sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui_manual"
```

The copper sphere follows the plane; the flange and mounting stem stay above it. Stop with `Ctrl+C`. Stop an earlier direct launch in the same partition before starting another, and select a fresh output directory. Initialize a fresh workspace using the [full build script](../../scripts/build.sh).

## Running and output

The verified installation uses ROS 2 Jazzy, Gazebo Harmonic, franka_ros2 3.6.1, franka_description 2.9.0 and libfranka 0.20.5. The default physics step is 50 μs; control and CSV sampling use 1 ms intervals. The trajectory lasts 36 s and the direct launch keeps the final reference active afterwards. A target real-time factor of 1 is a simulator setting; controller computation measurements are reported below.

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --output results/fic1_sphere_repeat
python3 scripts/fic1_run.py --physics-step 0.000025 --output results/fic1_sphere_half_repeat
python3 scripts/fic1_sphere_verify.py --run results/fic1_sphere_repeat --half-step results/fic1_sphere_half_repeat
python3 scripts/fic1_sphere_plot.py --run results/fic1_sphere_repeat
```

The runner selects an isolated ROS domain/Gazebo partition, records the experiment and closes its processes. Outputs include `fic1_controller.csv`, `fic1_contact.csv`, generated URDF/world/YAML, exact configuration and `fic1_validation.json`. The verifier adds step comparison and source/data hashes. These are local files in the Git-ignored `results/` directory.

For the approved static tool preview:

```bash
source scripts/simulation_env.sh
export ROS_DOMAIN_ID=86 GZ_PARTITION=fr3_sphere_preview
ros2 launch fr3_hmfc sphere_preview.launch.py gui:=true output_dir:="$PWD/results/sphere_preview_manual"
```

The static preview uses the preceding experiment's initial pose. The contact run solves its own initial configuration for the ball center and preload.

## Robot, tool and environment

| Item | Implementation |
| --- | --- |
| Robot | Official FR3, without a gripper |
| Tool chain | Fixed `fr3_link8` → `fr3_tool_stem` → `fr3_tool_ball` |
| Sphere | Radius 20 mm; center 80 mm along flange-local $+Z$ |
| Stem | Radius 8 mm; length 70 mm; 10 mm overlap with the sphere |
| Tool reach | 100 mm from flange to furthest sphere surface |
| Tool mass | Sphere 0.100 kg; stem 0.050 kg; total 0.150 kg |
| Flange-frame tool COM | $[0,0,0.065]^T$ m |
| COM inertia | Axisymmetric: $I_{xx}=I_{yy}=1.05\times10^{-4}$, $I_{zz}=1.76\times10^{-5}$ kg m² |
| Contact plane | Top of the displayed box, $z=0.200$ m; $x\in[0.25,0.95]$ m, $y\in[-0.225,0.225]$ m |
| Initial state | Ball center $x=0.450$ m, $z=0.220$ m minus 9.98 μm preload compression; zero joint velocity |
| Initial active angles | $q_2=0.286$ rad, $q_4=-2.02$ rad; remaining coordinates retain the existing posture |

Dimensions and masses are simulation design values. Inertias use uniform solid sphere/cylinder formulas with parallel-axis combination. The project-owned [Xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) wraps the installed official description; upstream sources retain their pinned revisions. The generated physical model includes the tool's rigid-body inertia. The clean bare-arm model plus `RobotState` load fields supplies an equivalent model to the controller.

## Sphere–plane contact

Let $p_b$ denote ball center, $r$ sphere radius and $n=[0,0,1]^T$. The surface point is $p_c=p_b-rn$. Compression and force are

$$
\delta=z_s+r-p_{b,z},\qquad
f=\begin{cases}\max(0,k\delta-d\dot p_{b,z}),&\delta>0,\\0,&\delta\leq0,\end{cases}
$$

with $k=10^6$ N/m and $d=10^3$ N s/m. The tool is rigid; the penalty law represents normal contact compliance. Tangential contact is frictionless. The normal force acts through the ball center; the contact plugin shifts its wrench to link7 and applies it to the Gazebo plant. Robot and tool motion are integrated by Gazebo. This plugin supplies the contact response, and the displayed surface marks its plane. The generated model uses the contact plugin to compute the applied reaction.

`fic1_contact.csv` records geometric ball state, applied force, physical-step force extrema, flange height, physical-step stem clearance minima and joint-speed bounds. The world-space contact point follows the sphere surface, while the flange stays above the plane.

## Interfaces and FIC1 control

The signal chain is controller → seven ros2_control effort interfaces → local adapter → official Franka Gazebo backend → loaded robot dynamics. The controller reads joint position/velocity/effort and the synchronized `fr3/robot_time`, `fr3/robot_model`, `fr3/robot_state` interfaces. `/joint_states`, `/tf`, `/tf_static` and bridged `/clock` support visualization and simulation timing.

`F_T_EE` translates the TCP to the sphere center; `m_total`, `F_x_Ctotal` and `I_total` carry the combined tool load. Pose, Jacobian, mass, Coriolis and gravity calculations use these fields. The official backend derives gravity from the full physical URDF and adds it once. The controller writes gravity-free torque; `tau_J_d` mirrors the preceding delivered command. The local adapter computes a loaded-model external-torque residual, filters it at 5 Hz and maps it to the ball-center wrench. `fr3_tcp` expresses that estimate in the ball frame.

The task coordinates are ball-center $X/Z$ and five held joints. The original quintic reference moves from desired $x=0.550$ to $0.750$ m over 36 s; initial actual $x=0.450$ m gives a 100 mm tracking transient. The normal reference is $p_{b,z,d}=0.220$ m. Gains remain $k_p=25$, $k_v=22$, $k_f=0$, posture gains 100/20, and target reaction 10 N. The existing 1 s smooth activation and 9.98 N preload-matched support are retained. [FIC1 theory](../../../hmfc/docs/TCST26-1104.md#fic-1-task-space-tracking) provides the motion/force law; this experiment uses its seven-coordinate realization with compliant contact.

## Configuration and build

| Source | Purpose |
| --- | --- |
| [fr3_sphere.urdf.xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | Approved tool geometry and inertia |
| [cartesian-fic1-sphere.launch.py](../../src/fr3_hmfc/launch/cartesian-fic1-sphere.launch.py) | Separate sphere case, default 50 μs physics |
| [gazebo_contact.py](../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py) | Model generation, load extraction, initial inverse kinematics, ros2_control and world |
| [sphere_tool.hpp](../../src/fr3_hmfc/include/fr3_hmfc/sphere_tool.hpp) | Franka state tool/load fields |
| [cartesian-fic1-contact-controller.cpp](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) / [fic1_contact.hpp](../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) | Shared control plugin, limits and task dynamics |
| [cartesian-fic1-contact-hardware.cpp](../../src/fr3_hmfc/src/cartesian-fic1-contact-hardware.cpp) / [cartesian-fic1-sphere-contact.cpp](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) | Timing/state adapter, load-aware wrench and sphere contact |
| [fic1_sphere_verify.py](../../scripts/fic1_sphere_verify.py) / [fic1_sphere_plot.py](../../scripts/fic1_sphere_plot.py) | Acceptance, source hashes, curves and replay |

After workspace initialization, rebuild C++ changes with:

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

Restart to apply model or launch changes. The sphere entry uses Gazebo; physical tool calibration and FCI operation belong to the device-validation stage. Original flange and ideal-lock entries retain their defaults.

## Validation and results

Both accepted runs completed 36 s with 36,001 synchronous controller samples. All seven joints passed position, speed, command/total torque and command-rate checks. Contact remained positive, with zero separation, limiting and command-state error.

| Metric | 50 μs main run | 25 μs check |
| --- | ---: | ---: |
| Physical-step minimum force (N) | 9.73 | 9.85 |
| Physical-step maximum force (N) | 10.1 | 10 |
| Final tangential error (mm) | 0.0031 | 0.0031 |
| Final Cartesian error (mm) | 0.0105 | 0.0105 |
| Maximum sphere compression (μm) | 10 | 10 |
| Minimum flange clearance (mm) | 79.6 | 79.6 |
| Physical-step minimum stem clearance (mm) | 22.1 | 22.1 |
| Continuous distal-mesh clearance lower bound (mm) | 36.4 | 36.4 |
| Maximum posture deviation (rad) | 7.58e-05 | 7.77e-05 |
| Minimum mapping singular value | 0.116 | 0.116 |
| Limited samples | 0 | 0 |
| Command-state error (N m) | 0 | 0 |
| Median controller computation (μs) | 157 | 140 |

The two steps differ in ball-center position by at most 0.874 μm. Force-estimate error after 2 s is at most 0.00635 N in the main run. The normal position includes approximately 10 μm of contact compression; final tangential error is reported separately from full Cartesian error.

The initial 100 μs diagnostic completed the same trajectory with force 9.48–10.1 N. Its minimum was below the frozen 9.5 N acceptance threshold. It remains under `results/fic1_spherical_tool/gazebo` with a failed acceptance report. Refining physics to 50/25 μs met the original thresholds while preserving gains, reference and control period.

Mesh clearance uses official link4–7 STL vertices at every 1 ms controller sample. A conservative reach-times-joint-speed bound covers motion between samples; the speed extrema include all physics steps. Stem clearance and force extrema are evaluated each physics step. Contact points remain within the displayed finite surface. This separates sampled geometry from the continuous clearance bound.

Build, Python/URDF checks, original-controller regression and the actual sphere-controller plugin fixture passed. Fifty loaded states matched the explicit tool URDF and equivalent `RobotState` model within $8.88\times10^{-16}$; sphere-center Jdot directional checks differed by at most $4.57\times10^{-13}$. The plugin passed preload/command continuity, smooth activation, reactivation and injected time/snapshot/joint-limit faults. The original 181-state model reduction and 50-state Jdot fixture also passed.

Local evidence: [main run](../../results/fic1_spherical_tool/final/fic1_validation.json), [half-step](../../results/fic1_spherical_tool/half_step/fic1_validation.json), [step comparison](../../results/fic1_spherical_tool/step_comparison.json), [source/data hashes](../../results/fic1_spherical_tool/sphere_provenance.json), [sphere model/plugin fixture](../../results/fic1_spherical_tool/sphere_model_contract.txt), [default fixture](../../results/fic1_spherical_tool/default_model_contract.txt). The experiment evaluates the new tool case directly and uses paired physics steps for numerical verification.

## Result previews

![Ball-center position tracking](../figures/fic1_spherical_tool/position.png)

![Contact force and filtered estimate](../figures/fic1_spherical_tool/contact_force.png)

The upper force panel magnifies the operating range; the lower panel shows the complete startup of the filtered estimate. The band represents physical-step extrema within each logging interval.

![Actual Gazebo sphere–plane contact](../figures/fic1_spherical_tool/gazebo_contact_closeup.png)

The image is the actual Gazebo scene during the 25 μs run, showing ball contact and the stem/wrist gap. The [full scene](../figures/fic1_spherical_tool/gazebo_contact.png) was captured from the 50 μs run. The [measured-state replay](../figures/fic1_spherical_tool/motion.gif) follows all seven recorded joints and renders the sphere at its computed center. [Media verification](../figures/fic1_spherical_tool/media_validation.json) records all 121 decoded frames and kinematic agreement.

| Quantity | Preview | Vector figure |
| --- | --- | --- |
| Position tracking | [PNG](../figures/fic1_spherical_tool/position.png) | [PDF](../figures/fic1_spherical_tool/position.pdf) |
| Velocity tracking | [PNG](../figures/fic1_spherical_tool/velocity.png) | [PDF](../figures/fic1_spherical_tool/velocity.pdf) |
| Contact force and estimate | [PNG](../figures/fic1_spherical_tool/contact_force.png) | [PDF](../figures/fic1_spherical_tool/contact_force.pdf) |
| Acceleration input | [PNG](../figures/fic1_spherical_tool/control_input.png) | [PDF](../figures/fic1_spherical_tool/control_input.pdf) |
| Joint torque | [PNG](../figures/fic1_spherical_tool/joint_torque.png) | [PDF](../figures/fic1_spherical_tool/joint_torque.pdf) |
| Joint velocity | [PNG](../figures/fic1_spherical_tool/joint_velocity.png) | [PDF](../figures/fic1_spherical_tool/joint_velocity.pdf) |
| Joint position | [PNG](../figures/fic1_spherical_tool/joint_position.png) | [PDF](../figures/fic1_spherical_tool/joint_position.pdf) |
| Posture and task mapping | [PNG](../figures/fic1_spherical_tool/posture.png) | [PDF](../figures/fic1_spherical_tool/posture.pdf) |
| Compression and clearance | [PNG](../figures/fic1_spherical_tool/clearance.png) | [PDF](../figures/fic1_spherical_tool/clearance.pdf) |

Plots use LaTeX text, 3.50 in single-column or 7.16 in double-column widths and vector PDF output. The [task handoff](../handoff/1121-4-fr3-spherical-tool/PROGRESS.md) records decisions and completion evidence.
