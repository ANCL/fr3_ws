# IAC1E2 FR3 spherical-tool contact from a 0° estimate

[English](iac1e2-fr3-0deg.md) | [简体中文](zh-cn/iac1e2-fr3-0deg.md)

This case starts with a correct normal estimate and a 100 mm tangential tracking error. It tests the direction estimate during motion correction. [Paired experiment report](ac1e2-iac1e2-comparison.md)

## Quick start

From the built workspace, run the following command. The Gazebo window stays open after the 36 s recording. Press Ctrl+C to stop.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1e2_sphere.launch.py gui:=true initial_angle_deg:=0 output_dir:="$PWD/results/iac1e2_0deg_gui"
```

## Running the experiment

For a headless batch run, use the following commands in ROS 2 Jazzy with Gazebo Harmonic. The two physics steps share a 1 ms control and logging interval.

```bash
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg 0 --output results/iac1e2_0deg_repeat
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg 0 --physics-step 0.000025 --output results/iac1e2_0deg_half_repeat
```

## Robot and contact

The seven-axis robot, 20 mm radius sphere, 9.98 N preload, unilateral spring-damper contact and reference trajectory match the [−20° IAC1E2 experiment](iac1e2-fr3-20deg.md). The ball center starts at $x=0.450$ m and the reference travels from 0.550 m to 0.750 m at $z_d=0.220$ m. The target force is 10 N.

## Interfaces and controller

The `ros2_control` controller uses the signed vertical component of the external wrench estimate, filtered at 5 Hz, and applies $u_f=f_d+k_f(f_d-f_m)$ along the estimated normal. The commanded force and Cartesian motion use the common first-second blend. The estimator starts at the first sample. The logged effective angle $\bar\theta=\hat\theta+\beta$ includes the momentum correction $\beta$. At activation the controller chooses $\hat\theta(0)=-\beta(0)$ to make $\bar\theta(0)=0$.

## Parameters and build

The launch entry selects the 0° case with `initial_angle_deg:=0`. The remaining gains are $k_p=25$, $k_v=22$, $k_f=1$ and $\gamma_I=0.2$. Run `./scripts/build.sh` and source `scripts/simulation_env.sh` after C++ changes. [Launch entry](../src/fr3_hmfc/launch/iac1e2_sphere.launch.py) · [Estimator](../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp)

Regenerate the main-run figures with the following command.

```bash
root=results/ac1e2_iac1e2_paired
python3 scripts/fic1_sphere_plot.py --iac1e2 --curves-only \
    --run "$root/iac1e2_0deg/gazebo" --figures "$root/iac1e2_0deg/figures"
```

## Validation and results

Both runs maintained contact for 36 s and recorded 36,001 control samples each. The peak effective-angle drift was 0.000725° at 50 μs and 0.000745° at 25 μs. The effective angle stays at zero in the rigid MATLAB ODE.

| Case and step | Minimum reaction (N) | Maximum reaction (N) | Final tangential error (μm) | Torque-limited samples |
| --- | ---: | ---: | ---: | ---: |
| 50 μs | 9.73 | 10.1 | 3.12 | 0 |
| 25 μs | 9.85 | 10 | 3.11 | 0 |

![Effective angle, internal angle and momentum correction](figures/iac1e2_fr3_0deg/iac1e2_adaptation.png)

| Signal | 0° |
| --- | ---: |
| Ball-center position | [PNG](figures/iac1e2_fr3_0deg/iac1e2_position.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_position.pdf) |
| Position tracking error | [PNG](figures/iac1e2_fr3_0deg/iac1e2_position_error.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_position_error.pdf) |
| Ball-center velocity | [PNG](figures/iac1e2_fr3_0deg/iac1e2_velocity.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_velocity.pdf) |
| Contact force | [PNG](figures/iac1e2_fr3_0deg/iac1e2_contact_force.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_contact_force.pdf) |
| Control inputs | [PNG](figures/iac1e2_fr3_0deg/iac1e2_control_input.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_control_input.pdf) |
| Joint torques | [PNG](figures/iac1e2_fr3_0deg/iac1e2_joint_torque.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_joint_torque.pdf) |
| Joint velocities | [PNG](figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.pdf) |
| Joint positions | [PNG](figures/iac1e2_fr3_0deg/iac1e2_joint_position.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_joint_position.pdf) |
| Angle estimates | [PNG](figures/iac1e2_fr3_0deg/iac1e2_adaptation.png) · [PDF](figures/iac1e2_fr3_0deg/iac1e2_adaptation.pdf) |

- IAC1E2 0° · [50 μs controller](../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_controller.csv) · [50 μs contact](../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_contact.csv) · [25 μs controller](../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_controller.csv) · [25 μs contact](../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../results/ac1e2_iac1e2_paired/iac1e2_0deg/ode/iac1e2_ode.csv)

[Plotting script](../scripts/fic1_sphere_plot.py) · [Verification and data hashes](../results/ac1e2_iac1e2_paired/comparison.json)
