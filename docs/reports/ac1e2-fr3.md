# AC1E2 spherical-tool contact on FR3

[English](ac1e2-fr3.md) | [简体中文](zh-cn/ac1e2-fr3.md)

AC1E2 uses the Cartesian motion error to estimate the normal of a horizontal contact surface while tracking a 36 s reference and a 10 N normal force. The two experiments start with the same 100 mm tangential tracking error and effective normal errors of 0° and −20°, respectively. [Paired experiment report](ac1e2-iac1e2-comparison.md)

## Quick start

From the built workspace, run either command in its own session. The Gazebo window stays open after the controller records 36 s. Stop the launch with Ctrl+C before reusing its ROS domain. Choose a fresh output directory for each run.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-ac1e2-sphere.launch.py gui:=true initial_angle_deg:=0 output_dir:="$PWD/results/ac1e2_0deg_gui"
# Stop the first launch before starting this case.
ros2 launch fr3_hmfc cartesian-ac1e2-sphere.launch.py gui:=true initial_angle_deg:=-20 output_dir:="$PWD/results/ac1e2_20deg_gui"
```

## Running the experiments

The batch runner starts an isolated headless Gazebo Harmonic session under ROS 2 Jazzy, activates the controller and stops the processes when the record is complete. Use `--physics-step 0.000025` and a fresh output directory for the half-step repeat.

```bash
python3 scripts/fic1_run.py --ac1e2 --initial-angle-deg 0 --output results/ac1e2_0deg_repeat
python3 scripts/fic1_run.py --ac1e2 --initial-angle-deg -20 --output results/ac1e2_20deg_repeat
```

| Case | Starting state | What to observe |
| --- | --- | --- |
| 0° | The estimated normal is vertical | Motion correction drives the estimated angle away from zero |
| −20° | The estimated normal is tilted | The initial update moves toward zero, then the estimate can cross it |

## Robot and contact

The FR3 carries a rigid 20 mm radius sphere with its center 80 mm from the flange. The tool mass is 0.150 kg. The ball center starts at $x=0.450$ m with zero velocity and a 9.98 N preload. The reference moves from 0.550 m to 0.750 m on a quintic over 36 s, at $z_d=0.220$ m. The contact plugin applies a unilateral spring-damper force through the sphere center along base $+Z$. The plane is at 0.200 m, with stiffness $10^6$ N/m and damping $10^3$ N·s/m. The force estimator uses the signed vertical component of the model-based external wrench, low-pass filtered at 5 Hz and initialized from the preload.

## Interfaces and controller

The same `ros2_control` controller commands all seven efforts. Cartesian motion uses $k_p=25$ and $k_v=22$, while joints 1, 3, 5, 6 and 7 use posture gains 100 and 20. With $e_p=p_d-p$ and $r=\dot e_p+(11-\sqrt{96})e_p$, AC1E2 integrates

$$
\dot{\hat\theta}_A=\operatorname{Proj}_{[-20.5^\circ,20.5^\circ]}\!
\left(\hat\theta_A,\;\gamma_A\frac{u_f}{f_d}
[\cos\hat\theta_A,\;\sin\hat\theta_A]r\right),
\qquad u_f=f_d+(f_d-f_m).
$$

The estimate sets the normal used for actuation in the base $X/Z$ plane. The update uses $u_f$ from the first cycle. During the first second the actuator blends the preloaded vertical force into the estimated-normal force and ramps up the Cartesian motion command. The CSV stores the angle, projected rate, blend, $u_f$, actual force command components and applied joint torques.

## Parameters and build

Run `./scripts/build.sh` and source `scripts/simulation_env.sh` after C++ changes. The main physics step is 50 μs, with a 25 μs repeat. Control and contact logs use a 1 ms interval. The launch entry sets the initial angle and the calibrated adaptation gain. The shared parameters define the reference conditions and the controller launch supplies the loaded description.

[Launch entry](../../src/fr3_hmfc/launch/cartesian-ac1e2-sphere.launch.py) · [Shared parameters](../../src/fr3_hmfc/config/cartesian-ac1e2-sphere.yaml) · [Adaptive update](../../src/fr3_hmfc/include/fr3_hmfc/ac1e2_estimator.hpp)

Regenerate the main-run figures as LaTeX-labeled PNG and vector PDF files.

```bash
root=results/ac1e2_iac1e2_paired
for angle in 0 20; do
    python3 scripts/fic1_sphere_plot.py --ac1e2 --curves-only \
        --run "$root/ac1e2_${angle}deg/gazebo" --figures "$root/ac1e2_${angle}deg/figures"
done
```

## Validation and results

All four runs completed 36 s with 36,001 control samples each and passed contact, clearance, joint-limit and rigid MATLAB ODE checks. The 0° case reached 11.9° at 0.427 s. The −20° case stayed within ±1° from 1.06 s. The frozen gain is 5.52.

| Case and step | Minimum reaction (N) | Maximum reaction (N) | Final tangential error (μm) | Torque-limited samples |
| --- | ---: | ---: | ---: | ---: |
| AC1E2 0°, 50 μs | 9.73 | 10.6 | 0.0663 | 0 |
| AC1E2 0°, 25 μs | 9.85 | 10.6 | 0.0658 | 0 |
| AC1E2 −20°, 50 μs | 9.71 | 10.1 | 0.0663 | 0 |
| AC1E2 −20°, 25 μs | 9.71 | 10 | 0.0658 | 0 |

![Angle estimate for the 0° case](../figures/ac1e2_fr3_0deg/ac1e2_adaptation.png)

| Signal | 0° | −20° |
| --- | ---: | ---: |
| Ball-center position | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_position.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_position.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_position.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_position.pdf) |
| Position tracking error | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_position_error.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_position_error.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_position_error.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_position_error.pdf) |
| Ball-center velocity | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_velocity.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_velocity.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_velocity.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_velocity.pdf) |
| Contact force | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_contact_force.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_contact_force.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_contact_force.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_contact_force.pdf) |
| Control inputs | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_control_input.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_control_input.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_control_input.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_control_input.pdf) |
| Joint torques | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_joint_torque.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_joint_torque.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_joint_torque.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_joint_torque.pdf) |
| Joint velocities | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_joint_velocity.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_joint_velocity.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_joint_velocity.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_joint_velocity.pdf) |
| Joint positions | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_joint_position.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_joint_position.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_joint_position.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_joint_position.pdf) |
| Angle estimates | [PNG](../figures/ac1e2_fr3_0deg/ac1e2_adaptation.png) · [PDF](../figures/ac1e2_fr3_0deg/ac1e2_adaptation.pdf) | [PNG](../figures/ac1e2_fr3_20deg/ac1e2_adaptation.png) · [PDF](../figures/ac1e2_fr3_20deg/ac1e2_adaptation.pdf) |

- AC1E2 0° · [50 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/ode/ac1e2_ode.csv)
- AC1E2 −20° · [50 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/ode/ac1e2_ode.csv)

[Plotting script](../../scripts/fic1_sphere_plot.py) · [Verification and data hashes](../../results/ac1e2_iac1e2_paired/comparison.json)
