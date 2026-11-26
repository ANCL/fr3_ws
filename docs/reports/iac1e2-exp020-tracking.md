# Shared IAC1E2 tracking in exp020

[English](iac1e2-exp020-tracking.md) | [简体中文](zh-cn/iac1e2-exp020-tracking.md)

Gazebo runs the IAC1E2 tracking code from `contact-control-franka` on the exp020 FR3 scene. The scene starts from the recorded approach pose with a gap above the table. The default run seeks contact, confirms contact and tracks a stationary reference for 12 s after confirmation. A short tracking run adds a 10 mm X reference. [exp020 scene](iac1-tracking-exp020-model.md)

## Quick start

```bash
cd /home/zichen24/Workspace/fr3_ws
./scripts/build.sh
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-tracking.launch.py gui:=true \
  output_dir:="$PWD/results/exp020_tracking_gui_$(date +%Y%m%d_%H%M%S)"
```

The controller releases the effort interfaces after the last sample and Gazebo stays open. The headless runner stops Gazebo after it receives the completion marker.

```bash
run_root="$PWD/results/exp020_tracking_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-tracking --tracking-dx 0.01 --output "$run_root/50us"
python3 scripts/fic1_run.py --iac1e2-exp020-tracking --tracking-dx 0.01 --physics-step 0.000025 --output "$run_root/25us"
python3 scripts/iac1e2_exp020_tracking_report.py "$run_root/50us" --half "$run_root/25us"
```

## Model, controller and configuration

| Item | Setting |
| --- | --- |
| Geometry | The exp020 FR3 model uses the recorded approach posture, the 15 mm sphere and the table at base-frame Z = 165 mm. The software EE and sphere center have distinct frame offsets. |
| Contact | The tracking scene uses a single-sided spring and damper from first contact. The provisional stiffness is 30 kN/m and damping is 800 N·s/m. The force estimate from the Gazebo hardware adapter drives the controller. The contact plugin logs the simulated reaction separately. |
| Shared control | IAC1E2 uses X–Z dynamics and drives joints 2 and 4. Joint PD holds the other five axes. The shared controller receives base-frame reaction estimates, evaluates the loaded model and returns seven joint torques under the backend gravity compensation convention. |
| Trial profile | The controller defaults to 4 N, zero displacement, a 10 s motion reference, a 12 s post-contact run, a 12 s approach force ramp and a 50 ms contact confirmation window. The hold derivative gains for joints 1, 3 and 7 are 20, 20 and 0.6. The supplied profile uses the local loopback address for offline configuration. |
| Time and limits | The controller targets a 1 ms cycle using the simulated robot clock. The default physics step is 50 µs. The core checks contact, joint excursions, torque, torque rate and model conditioning. |

The hardware CLI and Gazebo plugin link the same C++ target. On activation, the Gazebo adapter initializes the approach reference and wrench baseline from the same measured snapshot. The core sets the tracking reference when contact is confirmed.

The case YAML supplies the initial pose, physics and contact settings, ROS trial inputs, launch defaults and the name of the shared `.conf`. The launch snapshots the selected `.conf` and records its SHA-256 alongside the actual pose and physics parameters. The pose metadata includes the hardware log hash when the YAML uses the recorded approach pose. Use `tracking_config`, `dx_m` and `dz_m` to override the shared profile and X/Z offsets. [Shared library](../../src/contact-control-franka/control/force_control.cpp) · [Gazebo adapter](../../src/contact-control-franka/adapters/ros2_control/iac1e2_tracking_controller.cpp) · [Shared profile](../../src/contact-control-franka/config/cartesian_iac1e2_exp020_tracking.conf) · [Case YAML](../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-tracking.yaml)

## Verification

The offline replay compares the extracted control step with the original IAC1E2 callback inside a simulated state feed. The replay covers 495 cycle samples and five exit records. Torque, contact state, active torque limiting, reference and estimator fields match exactly. The executable also tests rejection of a repeated cycle period. [Replay code](../../src/contact-control-franka/tests/iac1e2_replay.cpp)

The Gazebo report checks measured approach clearance, sustained contact, force tracking, X–Z tracking, joint range and speed, torque magnitude and rate, effective angle, and step-size agreement. It produces `tracking_validation.json`, traces for the position and velocity, force and estimator, and joint position, speed and torque. Cartesian velocity in the plots is differentiated from the recorded position. The run directory also contains `tracking.csv`, `contact.csv` and the controller exit marker. [Report script](../../scripts/iac1e2_exp020_tracking_report.py)

Both references passed at both physics steps. The approach clearance was 2.14 mm. Contact was confirmed at about 2.75 s and held for at least 12 s. The peak simulated contact reaction was 6.10 N over the four runs. The maximum post-startup position difference between steps was 0.174 µm, taken over both references from 2 s after contact. The Gazebo contact timeout test stopped as expected, and the existing seven-axis regulation case passed its regression.

| Reference | Peak X–Z tracking error (mm) | Peak force error in the last 2 s (N) |
| --- | --- | --- |
| Stationary | 0.140 | 0.0844 |
| +10 mm X | 0.174 | 0.0989 |

After moving the approach reference to activation, both references passed the default 50 µs regression. Contact was confirmed at 2.75 s and held for 12 s in both runs. [Stationary validation](../../results/controller_compliance_50us/tracking/tracking_validation.json) · [10 mm validation](../../results/controller_compliance_50us/tracking_10mm/tracking_validation.json)

The original exp020 attachment triggered the joint-7 excursion guard in simulation. A separate tracking profile lowers the hold derivative gains for joints 1, 3 and 7 and uses a longer approach ramp and confirmation window. The new contact coefficients represent a provisional virtual surface. Bench validation requires the corresponding measured tool, contact and force-estimate data.

[Aggregate results](../../results/contact_controller_sim_real/summary.json) · [10 mm tracking CSV](../../results/contact_controller_sim_real/final_short50/tracking.csv) · [Contact CSV](../../results/contact_controller_sim_real/final_short50/contact.csv) · [Position and velocity](../../results/contact_controller_sim_real/final_short50/position_velocity.pdf) · [Force and adaptation](../../results/contact_controller_sim_real/final_short50/force_adaptation.pdf) · [Joint responses](../../results/contact_controller_sim_real/final_short50/joints.pdf)
