# IAC1E2 FR3 spherical-tool tracking

[English](iac1e2-fr3-20deg.md) | [简体中文](zh-cn/iac1e2-fr3-20deg.md)

The FR3 estimates the normal of a horizontal contact plane while tracking sphere-center motion and regulating the normal reaction. IAC1E2 uses $k_f=1$ with the same spherical tool as IAC1. The two cases start from an effective normal error of −20° or 0°. [IAC1 baseline](iac1-fr3-20deg.md) · [IAC1E2 design](../../../hmfc/docs/TCST26-1104.md#iac1e2)

## Quick start

Run the case from a built workspace. The Gazebo window remains open after the 36 s recording. Stop it with Ctrl+C.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1e2_sphere_gui_manual"
```

The default initial angle is −20°. For the 0° case, use `initial_angle_deg:=0` and a separate output directory. The sphere moves along the plane and holds the endpoint. Use a fresh output directory for each run. The GUI test observed the Gazebo window after recording with world time advancing from 36 to 37 s. [GUI evidence](../../results/iac1e2_fr3_20deg/gui_check/iac1e2_gui_after_completion.json)

## Running and output

The verified stack uses ROS 2 Jazzy, Gazebo Harmonic 8.15.0, franka_ros2 3.6.1, franka_description 2.9.0 and libfranka 0.20.5. The default physics step is 50 μs, and controller and log intervals are 1 ms in simulation time. The headless runner isolates its ROS domain and Gazebo partition and stops at the end of the recording.

```bash
source scripts/simulation_env.sh
angle=-20
run="results/iac1e2_reproduction/${angle#-}deg"
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg "$angle" --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg "$angle" --physics-step 0.000025 --output "$run/half_step"
python3 scripts/fic1_sphere_plot.py --iac1e2 --curves-only --run "$run/gazebo" --figures "$run/figures"
```

Set `angle=0` to start with the correct normal and a 100 mm tangential tracking error. The initial internal angle cancels the momentum correction so that the effective angle starts at zero.

The controller CSV records references, position and velocity, seven joint states and torques, task inputs, force feedback and the three estimator signals. The contact CSV records applied reaction and its extrema over each logging interval, together with tool clearance. The launch saves its generated URDF, SDF, YAML and run configuration.

## Robot, tool and contact

| Item | Setting |
| --- | --- |
| Robot | The controller tracks the ball-center $X/Z$ coordinates and holds five joint coordinates. |
| Sphere | 20 mm radius, 80 mm center offset along flange-local $+Z$ and 0.150 kg total tool mass. |
| Plane and reaction | Horizontal plane at $z=0.200$ m. The unilateral frictionless spring–damper reaction along base $+Z$ uses $10^6$ N/m and $10^3$ N s/m. |
| Initial state | $x=0.450$ m and zero velocity. The ball is compressed by 9.98 μm for a 9.98 N preload. |
| Reference | $x_d$ from 0.550 to 0.750 m over 36 s using a quintic. $z_d=0.220$ m and $f_d=10$ N. |

Gazebo integrates the rigid-body model. The contact plugin applies the sphere–plane reaction at the ball and records it independently of the controller. [Sphere and contact implementation](sphere-tool.md)

## Interfaces and control

The `iac1e2_controller` instance reads synchronized `fr3/robot_time`, `fr3/robot_model`, `fr3/robot_state` and joint state through ros2_control. It writes seven effort commands excluding gravity. The Gazebo backend supplies gravity and estimates the external wrench at the loaded sphere center using a 5 Hz torque-residual filter initialized from the simulated preload. The signed base-frame vertical force component is $f_m$, the scalar used by both the force command and estimator. The documented horizontal plane defines the measurement axis.

Let $b=A^{-1}e_1$ select the ball-center $X$ direction of the task map $A$, and let $w=Mb$. The effective angle is $\bar\theta=\hat\theta-\gamma w^T\dot q$ with $\gamma=0.2$. Its estimated normal in the $X/Z$ plane is $\bar n=[-\sin\bar\theta,\cos\bar\theta]^T$. The force command is $u_f=f_d+k_f(f_d-f_m)$. During the first second the controller blends the vertical preload into $-\bar n u_f$ and ramps the Cartesian acceleration command. The motion gains are $k_p=25$ and $k_v=22$, with held-joint gains of 100 and 20.

The internal angle rate uses the applied gravity-free command $\tau_c$ and model Coriolis term $c$,

$$
\dot{\hat\theta}=\gamma\left[b^T(\tau_c-c)+\dot w^T\dot q-f_m\sin\bar\theta\right].
$$

The implementation accumulates the change in $w$ with the preceding velocity and integrates the other terms at the robot clock interval. [Contact control law](../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) · [Estimator](../../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp)

## Parameters and build

| Source | Purpose |
| --- | --- |
| [IAC1E2 launch](../../src/fr3_hmfc/launch/cartesian-iac1e2-sphere.launch.py) | GUI, output directory and step size |
| [IAC1E2 YAML](../../src/fr3_hmfc/config/cartesian-iac1e2-sphere.yaml) | Controller selection and force-feedback gain |
| [Shared Gazebo setup](../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py) and [case parameters](../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml) | Preload, world, interfaces and physical settings |
| [Sphere Xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | Tool geometry and inertia |
| [Controller plugin](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) | Sampling, torque limits, force measurement and logging |

Rebuild after C++ changes and restart after launch or parameter changes. [Full build script](../../scripts/build.sh)

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## Verification and results

### Initial error −20°

At −20°, the 50 μs and 25 μs runs passed the contact, joint and torque, posture, clearance, force-law and angle convergence checks. The checks use logged force extrema across physics steps. The main run finished with 3.12 μm tangential error and 10.0 N reaction. [Main Gazebo validation](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_validation.json) · [Half-step validation](../../results/iac1e2_fr3_20deg/half_step/iac1e2_validation.json) · [Cross-platform results and tolerances](iac1e2-gazebo-matlab.md)

### Initial estimate 0°

Both runs maintained contact for 36 s and recorded 36,001 control samples each. The peak effective-angle drift was 0.000725° at 50 μs and 0.000745° at 25 μs. The effective angle stays at zero in the rigid MATLAB ODE.

| Case and step | Minimum reaction (N) | Maximum reaction (N) | Final tangential error (μm) | Torque-limited samples |
| --- | ---: | ---: | ---: | ---: |
| 50 μs | 9.73 | 10.1 | 3.12 | 0 |
| 25 μs | 9.85 | 10 | 3.11 | 0 |

## Result previews

![Gazebo sphere-center position tracking error in X and Z](../figures/iac1e2_fr3_20deg/iac1e2_position_error.png)

The signed position error is the reference minus the measured sphere-center position. The steady normal error is about 10 μm, corresponding to sphere–plane compression under the 10 N reaction.

![Gazebo sphere-center position and reference](../figures/iac1e2_fr3_20deg/iac1e2_position.png)

![Gazebo contact reaction, measured force and desired force](../figures/iac1e2_fr3_20deg/iac1e2_contact_force.png)

![Effective angle, internal estimate and momentum correction](../figures/iac1e2_fr3_20deg/iac1e2_adaptation.png)

| Signal | −20° | 0° |
| --- | --- | --- |
| Position tracking error | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_position_error.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_position_error.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_position_error.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_position_error.pdf) |
| Position | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_position.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_position.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_position.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_position.pdf) |
| Velocity | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_velocity.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_velocity.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_velocity.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_velocity.pdf) |
| Contact force | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_contact_force.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_contact_force.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_contact_force.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_contact_force.pdf) |
| Motion and force inputs | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_control_input.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_control_input.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_control_input.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_control_input.pdf) |
| Joint torque | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_joint_torque.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_joint_torque.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.pdf) |
| Joint velocity | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_joint_velocity.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_joint_velocity.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.pdf) |
| Joint position | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_joint_position.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_joint_position.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_position.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_position.pdf) |
| Adaptive parameters | [PNG](../figures/iac1e2_fr3_20deg/iac1e2_adaptation.png) · [PDF](../figures/iac1e2_fr3_20deg/iac1e2_adaptation.pdf) | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_adaptation.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_adaptation.pdf) |

[Plotting script](../../scripts/fic1_sphere_plot.py) · [Controller data](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_controller.csv) · [Applied contact data](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_contact.csv) · [Paired results and 0° data](ac1e2-iac1e2-comparison.md)
