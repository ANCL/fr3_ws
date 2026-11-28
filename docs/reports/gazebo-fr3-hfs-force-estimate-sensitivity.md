# FR3 HFS force-estimate sensitivity

[简体中文](zh-cn/gazebo-fr3-hfs-force-estimate-sensitivity.md)

This study uses FR3 Run 04 telemetry to set disturbance levels for the existing 2 N Cartesian force controller and 3 N IAC1E2 controller. The load-aware HFS estimator supplies the baseline.

## Quick start

From the workspace root, launch the IAC1 fluctuation case in Gazebo. The GUI stays open after the recorder finishes. Press Ctrl+C to exit and use a fresh output directory for each run. Profile generation uses the matched HFS Run 04 bag.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
study="$PWD/results/hfs-force-estimate-sensitivity"
python3 scripts/gazebo_fr3_hfs_force_error_profiles.py "$study/profiles"
python3 scripts/gazebo_fr3_hfs_force_error_run.py iac1 "$study/gui-example" \
  --profile "$study/profiles/fluctuation.txt" --gui
```

Use `force` for pure force control. Omit `--profile` for the baseline. Omit `--gui` for a headless run that exits after the controller terminates and the commanded efforts return to zero. Give concurrently running cases distinct `--domain` values. The report script reads runs named `baseline`, `tare_bias`, `bias`, `drift`, and `fluctuation` under both `force` and `iac1`.

```bash
python3 scripts/gazebo_fr3_hfs_force_error_report.py "$study"
```

## Scene and error model

The trials use ROS 2 Jazzy, Gazebo Harmonic, the HFS robot with fixed fingers and sphere, and the default initial conditions of each controller. Both paired groups use a 0.200 ms physics step and a controller manager configured at 5 kHz. The existing ROS 2 launches default to 50 µs. The analytical contact model uses the default zero friction. Within each group, all five cases share the robot, world, and controller YAML. The two controllers have different references and durations, so each set is evaluated against its own baseline. [HFS model](../models/gazebo-fr3-hfs.md) · [Force control](gazebo-fr3-hfs-cartesian-force.md) · [IAC1E2](gazebo-fr3-hfs-iac1e2.md)

Subtract the matched HFS estimate from the FR3 base-frame Z estimate at the Run 04 sample times, using the 5–35 s interval after the force ramp starts. Fit a constant and a linear trend by least squares. Replay the remaining trace with linear interpolation at about 50 Hz and reverse playback at the end of the measured window to maintain continuity. Set the tare bias to the median of the taring samples at least 20 ms before the ramp. Run 12 also showed a negative reading during tare. The fit uses Run 04, whose difference from simulation reflects both contact dynamics and estimation error. [FR3 Run 04 bag](../../data/hybrid_run_04_0/metadata.yaml) · [Matched HFS run](gazebo-fr3-hfs-hybrid-run04-friction.md) · [Profile generation](../../scripts/gazebo_fr3_hfs_force_error_profiles.py)

| Case | Equivalent feedback error along base Z |
| --- | --- |
| `baseline` | Zero |
| `tare_bias` | −2.53 N throughout |
| `bias` | Ramps to −0.527 N over 0.100 s, beginning 1.50 s after activation |
| `drift` | Increases at +0.00726 N/s from 1.50 s after activation |
| `fluctuation` | Replays the detrended residual beginning 1.50 s after activation with a 0.100 s fade-in. The source standard deviation is 0.371 N. |

## Interfaces and configuration

After the existing load-aware estimation and filtering, `HfsHardware` projects the base-Z error into stiffness axes and applies the robot-on-environment sign to `fr3_tcp/force.*`. The controllers retain their existing base-frame transform and tare. Pure force control uses the tared Z component. IAC1 uses the planar force magnitude, including in its adaptation law. The Gazebo analytical contact log supplies a separate simulated normal-force reference. [HFS hardware](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [Controller code](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

Both controller launches accept `force_error_profile`. Each row contains whitespace-separated time in seconds and additive error in newtons. Time starts at zero and increases strictly. The hardware interpolates between samples and holds the last value. The clock starts when the effort interfaces are claimed, and the first sample applies before that point. Omit the argument to use the original load-aware estimate. The run script waits until all seven joint speeds stay within 0.005 rad/s for 0.500 s before activating the controller. It saves `tracking.csv`, `joint_states.csv`, `contact.csv`, the expanded URDF, controller YAML, and launch log. [Run script](../../scripts/gazebo_fr3_hfs_force_error_run.py)

## Verification and results

Evaluate the normal force from the analytical contact log. The comparison windows after activation are 2.75–4.00 s for pure force control and 5.00–35.0 s for IAC1. The report script checks matched expanded robot models, controller YAML, and world files within each group. It also checks the terminal phase and zero terminal effort commands for all seven joints. The traces align by ROS simulation time or, when clock captures are incomplete, by tool height around first contact. [Result directory](../../results/hfs-force-estimate-sensitivity/) · [Analysis script](../../scripts/gazebo_fr3_hfs_force_error_report.py)

### Pure force control

| Case | Mean analytical normal force (N) | RMSE relative to 2 N (N) | Mean feedback (N) |
| --- | ---: | ---: | ---: |
| Baseline | 2.00 | 0.00295 | 2.00 |
| Tare bias | 2.00 | 0.00450 | 2.00 |
| Post-tare bias | 2.32 | 0.325 | 1.79 |
| Drift | 2.00 | 0.00446 | 2.01 |
| Fluctuation | 2.12 | 0.124 | 1.88 |

All five cases finished and ramped the commands to zero. Taring removed the constant offset in place before activation. The negative post-tare bias increased PI compression, raising the mean normal force by 0.321 N. The replay segment over the short force-hold window has an input mean of −0.232 N. Its RMSE includes the resulting shift. The normal-force standard deviation rose from 0.00121 to 0.0317 N. [Force and control input](../../results/hfs-force-estimate-sensitivity/force/figures/force.pdf) · [Tool motion](../../results/hfs-force-estimate-sensitivity/force/figures/motion.pdf) · [Joint position](../../results/hfs-force-estimate-sensitivity/force/figures/joint-q.pdf) · [Joint velocity](../../results/hfs-force-estimate-sensitivity/force/figures/joint-dq.pdf) · [Joint effort](../../results/hfs-force-estimate-sensitivity/force/figures/joint-effort.pdf)

### IAC1E2

| Case | Mean analytical normal force (N) | RMSE relative to 3 N (N) | X position RMSE (mm) | Final adaptive estimate (°) |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 2.91 | 0.0957 | 1.39 | 4.45 |
| Tare bias | 2.91 | 0.0954 | 1.39 | 4.45 |
| Post-tare bias | 3.16 | 0.160 | 1.52 | 4.50 |
| Drift | 2.84 | 0.162 | 1.36 | 4.44 |
| Fluctuation | 2.91 | 0.204 | 1.39 | 4.45 |

All five cases completed the 80 mm reference and ramped the commands to zero. The negative post-tare bias raised the mean normal force by 0.255 N, with the controller seeing a mean of 2.63 N. The positive drift reduced the mean normal force by 0.0650 N. Fluctuation raised the normal-force standard deviation from 0.0133 to 0.180 N, with a minimum of 2.45 N in the comparison window. The X error and final adaptive estimate remained close to baseline in the fluctuation case. These trials use the default adaptation gain of 0.001 and disturbances along the base Z axis. [Force and control input](../../results/hfs-force-estimate-sensitivity/iac1/figures/force.pdf) · [Tool motion and adaptive estimate](../../results/hfs-force-estimate-sensitivity/iac1/figures/motion.pdf) · [Joint position](../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-q.pdf) · [Joint velocity](../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-dq.pdf) · [Joint effort](../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-effort.pdf)

The archived 50 µs IAC1 baseline has a 2.91 N mean and 0.0948 N RMSE over the same window. The 0.200 ms baseline has a 2.91 N mean and 0.0957 N RMSE. Trials with startup transients or incomplete joint recordings were archived and rerun. Across the ten final runs, the mean feedback during tare was within 0.0100 N of its expected value. [Summary](../../results/hfs-force-estimate-sensitivity/summary.json) · [Profile calibration](../../results/hfs-force-estimate-sensitivity/profiles/calibration.json) · [Archived trials](../../results/hfs-force-estimate-sensitivity/attempts/)
