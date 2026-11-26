# IAC1: FR3 spherical tool, −20° initial normal error

[English](iac1-fr3-20deg.md) | [简体中文](zh-cn/iac1-fr3-20deg.md)

IAC1 uses the same FR3 sphere–plane setup as FIC1. The arm starts at rest in preloaded contact, with an effective normal error of −20°. The independent MATLAB comparison uses the `fr3_20deg` rigid-contact ODE. [Gazebo setup](sphere-tool.md) · [MATLAB reference](../../../hmfc/docs/fic1-fr3-20deg.md)

## Quick start

From the built workspace, run the 36 s trajectory and keep the Gazebo window open afterwards.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1_sphere_gui_manual"
```

The sphere moves along the plane, then holds the final reference. Stop with `Ctrl+C`. Use a fresh output directory and stop any earlier direct launch in the same Gazebo partition.

The direct GUI launch was checked after recording. Its Gazebo window remained visible at world time 49.5 s. [GUI verification](../../results/iac1_fr3_20deg/iac1_gui_after_completion.txt)

## Running and output

The verified stack is ROS 2 Jazzy, Gazebo Harmonic, franka_ros2 3.6.1, franka_description 2.9.0 and libfranka 0.20.5. The controller and log run at 1 ms in simulation time, with 50 μs and 25 μs physics steps. The runner isolates the ROS domain and Gazebo partition and stops its processes after the recording finishes.

```bash
source scripts/simulation_env.sh
run=results/iac1_reproduction
python3 scripts/fic1_run.py --iac1 --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1 --physics-step 0.000025 --output "$run/half_step"
matlab -batch "addpath('scripts'); iac1_export_reference('../hmfc','$run/reference')"
python3 scripts/iac1_verify.py --run "$run/gazebo" --half-step "$run/half_step" --ode "$run/reference/iac1_ode.csv"
python3 scripts/fic1_sphere_plot.py --run "$run/gazebo" --ode "$run/reference/iac1_ode.csv"
```

The outputs include `iac1_controller.csv` with joint, task and estimator states, `iac1_contact.csv` with physical-step force extrema and clearances, and the generated URDF, world, controller YAML and configuration. The verifier writes per-run `iac1_validation.json` and a paired `iac1_comparison.json` with data hashes. The exporter runs the stock IAC1 ODE in MATLAB R2026b Update 1 and writes into this workspace. The raw data under `results/` stay local.

## Robot, tool and environment

| Item | Setting |
| --- | --- |
| Robot | The task coordinates are ball-center $X/Z$ and five held joint coordinates. |
| Tool | Rigid sphere of radius 20 mm, center 80 mm along flange-local $+Z$, tool mass 0.150 kg. |
| Plane | Top of the box at $z=0.200$ m. Positive reaction points along base $+Z$. |
| Contact | Frictionless unilateral spring-damper law with $k=10^6$ N/m and $d=10^3$ N s/m. |
| Initial state | Ball center at $x=0.450$ m and $z=0.220$ m minus 9.98 μm of preload compression. Joint velocities are zero. |
| Reference | Quintic $x_d$ from 0.550 to 0.750 m in 36 s, $z_d=0.220$ m, $f_d=10$ N. |
| Gains | $k_p=25$, $k_v=22$, $k_f=0$, $\gamma=0.20$. Posture gains 100 and 20. |

The contact model applies the reaction at the spherical tool and shifts the wrench to link 7. Gazebo integrates the arm and fixed tool. The scene, preload equilibrium and 1 s smooth startup are shared with FIC1. [Sphere contact model](sphere-tool.md#sphereplane-contact)

## Interfaces and IAC1 control

The `iac1_controller` instance of `Fic1Controller` samples the synchronized Franka state and model through ros2_control and commands seven gravity-free joint torques. The Gazebo backend adds the loaded model’s gravity. The adapter estimates the ball-center external wrench from the joint-torque residual using a 5 Hz filter. IAC1 uses the norm of its three force components as scalar $f_m$. The contact plugin’s applied force is logged independently for validation.

Let $A$ map $\dot q$ to the velocity of the seven task coordinates, and let $b=A^{-1}e_1$, where $e_1$ selects the ball-center $X$ coordinate. The tangential component of task momentum is $m_x=w^T\dot q$ with $w=Mb$. The estimator computes $\beta=-\gamma m_x$ and $\bar\theta=\hat\theta+\beta$. Its force direction in the $X/Z$ plane is $\bar n=[-\sin\bar\theta,\cos\bar\theta]^T$. At activation $\hat\theta=\bar\theta_0-\beta_0$. The smooth startup blends nominal preload support into $-f_d\bar n$ while ramping the task acceleration command.

The IAC1 update in these coordinates is

$$
\dot{\hat\theta}=\gamma\left[b^T(\tau_c-c)+\dot w^T\dot q - f_m\sin\bar\theta\right],
$$

where $\tau_c$ is the delivered gravity-free command and $c$ is the loaded Coriolis vector. At each controller tick, the implementation integrates the configuration term with $(w_k-w_{k-1})^T\dot q_{k-1}$ and integrates the other terms using their preceding sample and the elapsed robot time. This uses the model and joint state along with the scalar force estimate. The same tracking, posture, startup and joint command limits apply as in FIC1. [IAC1 derivation](../../../hmfc/docs/TCST26-1104.md#iac-1-task-space-control-uncertain-surface-angle)

## Configuration and build

| Source | Purpose |
| --- | --- |
| [cartesian-iac1-sphere.launch.py](../../src/fr3_hmfc/launch/cartesian-iac1-sphere.launch.py) | IAC1 entry point and GUI, step-size and output options |
| [fr3_sphere.urdf.xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) and [cartesian-fic1-contact.yaml](../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml) | Shared tool and contact case |
| [iac1_estimator.hpp](../../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp) and [fic1_contact.hpp](../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) | Adaptive gains and initial angle, seven-coordinate motion and force command |
| [iac1_export_reference.m](../../scripts/iac1_export_reference.m), [iac1_verify.py](../../scripts/iac1_verify.py) and [fic1_sphere_plot.py](../../scripts/fic1_sphere_plot.py) | Independent MATLAB export, validation and figures |

Initialize a fresh workspace with the full build script. After controller changes, rebuild and restart the launch. [Full build script](../../scripts/build.sh)

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## Validation and results

The MATLAB ODE starts with its full controller, uses exact scalar reaction and constrains an unloaded two-joint FR3 flange to the plane. Gazebo applies 1 s of smooth activation, estimates the scalar force, and controls the ball center. The comparison adds the 20 mm sphere radius to the ODE’s vertical position and aligns signals at controller activation. The normal displacement from spring compression therefore remains visible.

Both physics steps finished the full 36 s with 36,001 controller samples, continuous contact and zero limited samples. All seven joints passed the position, speed and torque checks. The interval bound for distal link clearance was 36.3 mm at both steps. Minimum stem clearance was 22.1 mm. Final tangential tracking error was 3.12 μm at 50 μs and 3.11 μm at 25 μs.

| Metric | 50 μs main | 25 μs check |
| --- | ---: | ---: |
| Physical-step force range (N) | 9.18–10.1 | 9.18–10.0 |
| Peak held-joint deviation, full run (rad) | 0.0342 | 0.0341 |
| Peak held-joint deviation from 2 s (rad) | 0.00601 | 0.00599 |
| Effective angle stays within ±1° from (s) | 1.58 | 1.58 |
| Peak effective-angle difference vs. ODE (°) | 0.952 | 0.925 |
| Peak sphere-center position difference vs. ODE, full run (mm) | 28.9 | 28.9 |
| Peak velocity difference vs. ODE, full run (mm/s) | 79.5 | 79.5 |
| Peak force difference vs. ODE, full run (N) | 1.81 | 1.69 |
| Peak position difference vs. ODE from 8 s (μm) | 15.6 | 15.7 |
| Peak velocity difference vs. ODE from 8 s (μm/s) | 13.3 | 13.3 |
| Peak force difference vs. ODE from 2 s (N) | 0.108 | 0.108 |

The ODE angle stayed within ±1° from 1.43 s. The startup force traces differ in direction. The rigid ODE starts at 11.5 N and approaches 10 N from above. The Gazebo tool starts with 9.98 N of preload, dips to 9.18 N during adaptation, then returns to 10 N. Applying the FIC1 full-run 9.5 N lower force limit and 0.01 rad posture tolerance would flag this transient. The IAC1 check requires positive contact throughout and applies the 0.01 rad posture tolerance from 2 s, alongside the force comparison below.

Halving the physics step changed the ball-center trajectory by at most 53.5 μm and the effective angle by at most 0.054°. In the main run, the angle trace differed from the integrated angle equation by at most 0.0605°. After 2 s the scalar force estimate differed from the applied force by at most 0.014 N.

The comparison checks position and velocity from 8 s against 1 mm and 5 mm/s tolerances, and force extrema from 2 s against a 0.5 N tolerance. The Gazebo runs also check positive contact, joint and clearance bounds, command continuity, and convergence of the effective angle. The latter is checked against both the MATLAB trace and the integrated effective-angle equation evaluated with Gazebo’s logged reaction. The two physics steps are compared at the same 1 ms controller period.

Local evidence includes the [main run](../../results/iac1_fr3_20deg/gazebo/iac1_validation.json), [half-step run](../../results/iac1_fr3_20deg/half_step/iac1_validation.json), [comparison and hashes](../../results/iac1_fr3_20deg/iac1_comparison.json), [fresh MATLAB data](../../results/iac1_fr3_20deg/reference/iac1_ode.csv), and [loaded model and controller fixture](../../results/iac1_fr3_20deg/iac1_fixture_sphere.log).

## Result previews

![Ball-center tracking and height offset](../figures/iac1_fr3_20deg/iac1_position.png)

![IAC1 effective angle, internal angle and momentum correction](../figures/iac1_fr3_20deg/iac1_adaptation.png)

![Measured scalar force, applied reaction and MATLAB reference](../figures/iac1_fr3_20deg/iac1_contact_force.png)

[Measured-state replay](../figures/iac1_fr3_20deg/iac1_motion.gif) · [Scene at 18 s](../figures/iac1_fr3_20deg/iac1_scene.png)

![Gazebo sphere–plane contact during the trajectory](../figures/iac1_fr3_20deg/iac1_gazebo_contact.png)

| Signal | Preview | Vector PDF |
| --- | --- | --- |
| Position | [PNG](../figures/iac1_fr3_20deg/iac1_position.png) | [PDF](../figures/iac1_fr3_20deg/iac1_position.pdf) |
| Velocity | [PNG](../figures/iac1_fr3_20deg/iac1_velocity.png) | [PDF](../figures/iac1_fr3_20deg/iac1_velocity.pdf) |
| Contact force | [PNG](../figures/iac1_fr3_20deg/iac1_contact_force.png) | [PDF](../figures/iac1_fr3_20deg/iac1_contact_force.pdf) |
| Motion and force inputs | [PNG](../figures/iac1_fr3_20deg/iac1_control_input.png) | [PDF](../figures/iac1_fr3_20deg/iac1_control_input.pdf) |
| Joint torque | [PNG](../figures/iac1_fr3_20deg/iac1_joint_torque.png) | [PDF](../figures/iac1_fr3_20deg/iac1_joint_torque.pdf) |
| Joint velocity | [PNG](../figures/iac1_fr3_20deg/iac1_joint_velocity.png) | [PDF](../figures/iac1_fr3_20deg/iac1_joint_velocity.pdf) |
| Joint position | [PNG](../figures/iac1_fr3_20deg/iac1_joint_position.png) | [PDF](../figures/iac1_fr3_20deg/iac1_joint_position.pdf) |
| Adaptive parameters | [PNG](../figures/iac1_fr3_20deg/iac1_adaptation.png) | [PDF](../figures/iac1_fr3_20deg/iac1_adaptation.pdf) |
| Posture and clearance | [Posture](../figures/iac1_fr3_20deg/iac1_posture.png) · [Clearance](../figures/iac1_fr3_20deg/iac1_clearance.png) | [Posture](../figures/iac1_fr3_20deg/iac1_posture.pdf) · [Clearance](../figures/iac1_fr3_20deg/iac1_clearance.pdf) |
