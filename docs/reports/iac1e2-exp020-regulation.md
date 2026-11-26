# FR3 exp020 IAC1E2 force regulation with zero tangential displacement

[English](iac1e2-exp020-regulation.md) | [简体中文](zh-cn/iac1e2-exp020-regulation.md)

This case tests **4 N** force regulation with a tool axis perpendicular to the table and constant tangential references in the [exp020 Gazebo model](iac1-tracking-exp020-model.md). The horizontal plane's true angle and the initial effective estimate are both **0°**. Adaptation remains active. Contact compliance and force control determine the normal displacement.

## Quick start

Open the experiment from the built worktree. Gazebo stays open after the 12 s recording and the arm continues regulating the target force.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-regulation.launch.py gui:=true output_dir:="$PWD/results/iac1_tracking_exp020/gui_$(date +%Y%m%d_%H%M%S)"
```

## Headless runs

Use a 50 μs main physics step and a 25 μs refinement. Both cases use a 1 ms controller and logging interval. Use a fresh output directory for each run.

```bash
run_root="$PWD/results/iac1_tracking_exp020/repeat_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --output "$run_root/50us"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --physics-step 0.000025 --output "$run_root/25us"
python3 scripts/iac1e2_exp020_regulation_report.py "$run_root/50us" --half "$run_root/25us"
```

## Model and settings

| Item | Setting |
| --- | --- |
| Hardware geometry | Table height 165 mm, sphere diameter 15 mm, flange to sphere center 235.5 mm, and flange to software EE 103.4 mm. The exp020 tool assembly has a provisional modeled mass of 0.806 kg with approximate envelopes and inertias. |
| Vertical initial pose | Keep the exp020 initial software EE X/Y and joint 1. Solve for contact with the tool axis pointing down along the table normal, using the nearest orientation to the recorded reference about that axis. The sphere center starts at the table height plus its radius minus 1 μm. |
| Contact | Frictionless unilateral spring–damper contact with provisional stiffness $10^6$ N/m and damping $10^3$ N·s/m. A 0.5 s quintic force ramp takes the reference from a 1 N preload to 4 N. |
| Control objectives | Hold the EE X/Y and orientation along with one redundant joint coordinate. Position and velocity gains are 100 and 10 in X/Y and 100 and 20 for orientation and the redundant joint. The force gain 0.2 and adaptation gain 0.4 come from the supplied exp020 configuration. |

[Geometry and base model](iac1-tracking-exp020-model.md) · [Experiment parameters and initial angles](../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-regulation.yaml)

## Controller and signals

The geometric Jacobian is evaluated at the software EE and contact is applied at the sphere center. Inverse dynamics in seven independent motion coordinates holds the tangential pose with zero normal motion acceleration reference. The compression command is $u_f=\operatorname{clip}(f_d+0.2(f_d-f_m),0,10)$ along the estimated normal. The feedback $f_m$ is the signed vertical external force estimate after the backend's 5 Hz filter. The contact plugin separately logs the physical reaction $f$. The controller logs the effective angle $\bar\theta$, internal angle $\hat\theta$, and momentum correction $\beta$. The estimator uses the applied joint torque in the momentum drift calculation.

This is a stationary force regulation case based on the exp020 hardware geometry. Dedicated attitude and transverse control keep the tool vertical. The run starts from preloaded contact and uses the vertical force component for feedback. The results below describe this experiment.

`held_joint` uses joint numbers 1 through 7. The controller validates the ROS integer before converting it to an internal index. The default profile holds joint 1.

[Controller](../../src/fr3_hmfc/src/cartesian-iac1e2-exp020-regulation-controller.cpp) · [Launch and payload computation](../../src/fr3_hmfc/launch/cartesian-iac1e2-exp020-regulation.launch.py) · [Verification and plotting script](../../scripts/iac1e2_exp020_regulation_report.py)

## Validation and results

The report checks continuous contact, the final 2 s force errors, tangential drift, tool tilt, effective angle, stem clearance, torque, and torque rate. Settling time is the time after which the tracked force remains within ±0.1 N of the final target.

Both runs passed the 12 s checks. The force reference reaches 4 N at 0.5 s. From that time, both the estimate and the physical reaction remain within 4 N ± 0.1 N. The main run's physical force ranged from **0.625 to 4.01 N**, and its normal travel was **3.33 μm**. Both runs had zero torque-limited samples.

| Metric | 50 μs | 25 μs |
| --- | ---: | ---: |
| Control samples | 12,000 | 12,000 |
| Maximum final 2 s physical force error (N) | $4.17\times10^{-8}$ | $1.09\times10^{-8}$ |
| Maximum final 2 s estimated force error (N) | $4.11\times10^{-8}$ | $1.07\times10^{-8}$ |
| Peak tangential drift (μm) | 0.571 | 0.570 |
| Peak tool tilt (°) | $1.00\times10^{-4}$ | $1.00\times10^{-4}$ |
| Peak effective angle deviation (°) | $1.19\times10^{-7}$ | $1.22\times10^{-7}$ |
| Minimum stem clearance (mm) | 7.50 | 7.50 |

After 2 s the peak physical force difference between steps was $4.23\times10^{-8}$ N. These errors describe a simulation with matching nominal contact and dynamics parameters. Hardware force accuracy depends on calibration of the payload, tip compliance, wrench estimate, and table normal.

The default 50 µs regression passed after the joint-number validation change. The stationary run completed 12 s with a final 2 s peak reaction error of $4.15\times10^{-8}$ N. The run with a friction coefficient of 0.5 and a 1.5 N disturbance also passed. Its peak force error during the disturbance was 0.0983 N. [Stationary validation](../../results/controller_compliance_50us/regulation_nominal/regulation_validation.json) · [Friction validation](../../results/controller_compliance_50us/regulation_friction/friction_validation.json)

| Files | Records |
| --- | --- |
| 50 μs | [Control CSV](../../results/iac1_tracking_020/regulation_50us/regulation.csv) · [Contact CSV](../../results/iac1_tracking_020/regulation_50us/contact.csv) · [Validation](../../results/iac1_tracking_020/regulation_50us/regulation_validation.json) |
| 25 μs | [Control CSV](../../results/iac1_tracking_020/regulation_25us/regulation.csv) · [Contact CSV](../../results/iac1_tracking_020/regulation_25us/contact.csv) · [Validation](../../results/iac1_tracking_020/regulation_25us/regulation_validation.json) |
| Comparison and plots | [Step comparison](../../results/iac1_tracking_020/regulation_50us/regulation_step_comparison.json) · [Force and adaptation](../../results/iac1_tracking_020/regulation_50us/force_and_adaptation.pdf) · [Position, velocity and attitude](../../results/iac1_tracking_020/regulation_50us/position_velocity_attitude.pdf) · [Joint position, velocity and torque](../../results/iac1_tracking_020/regulation_50us/joint_responses.pdf) |

The GUI check confirmed that the window remains open and physics continues after recording. [GUI validation](../../results/iac1_tracking_020/regulation_gui/gui_validation.json) · [Gazebo screenshot](../../results/iac1_tracking_020/regulation_gui/gazebo.png)
