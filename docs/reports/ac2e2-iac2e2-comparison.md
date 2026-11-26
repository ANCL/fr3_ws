# Paired FR3 comparison of AC2E2 and IAC2E2

[English](ac2e2-iac2e2-comparison.md) | [简体中文](zh-cn/ac2e2-iac2e2-comparison.md)

The experiments compare adaptation with the same scalar intrinsic reference, direct force feedback, sphere–plane contact model and torque map. FIC2 supplies the matched full-information benchmark for the calibrated-angle tests. [AC2E2 guide](ac2e2-fr3.md) · [IAC2E2 guide](iac2e2-fr3.md)

## Quick start

From the built task worktree, launch either independent Gazebo entry. The GUI stays open after the recording. Use distinct output directories for the two runs.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-ac2e2-sphere.launch.py gui:=true \
    intrinsic_setpoint_m:=-0.06164 initial_angle_deg:=0.25 output_dir:="$PWD/results/ac2e2_gui"
ros2 launch fr3_hmfc cartesian-iac2e2-sphere.launch.py gui:=true \
    intrinsic_setpoint_m:=-0.06164 initial_angle_deg:=0.25 output_dir:="$PWD/results/iac2e2_gui"
```

## Running the comparison

Use the following headless sequence from the workspace root. Both the controller and contact plugin log at 1 ms. The physics step is 50 µs, with 25 µs repeats for the calibrated-angle and $-20^\circ$ cases and selected sensitivity and sensing cases.

```bash
source scripts/simulation_env.sh
for stage in scan calibration probes paired large-angle tracking; do
    python3 scripts/ac2e2_gazebo_matrix.py "$stage" --jobs 3
done
for stage in scan probes paired large-angle tracking; do
    python3 scripts/ac2e2_gazebo_report.py "$stage"
done
python3 scripts/ac2e2_gazebo_plot.py --all-plots
```

[Case matrix](../../scripts/ac2e2_gazebo_matrix.py) · [Fixed setpoints and gains](../../src/fr3_hmfc/config/ac2e2-paired-cases.json) · [Run data](../../results/ac2e2_iac2e2/)

## Robot, contact and command interface

The seven-axis FR3 carries the 150 g stem–sphere assembly. The analytic frictionless contact applies the normal reaction to the sphere in a horizontal plane. Both controllers use the same loaded-model 5 Hz filtered normal-force estimate. The tool, analytic contact and ros2_control backend are the same as in the individual guides. All methods share the 1 s startup blend, joint posture gains, effort limits and torque-rate limits.

The startup anchor is the initial ball center $p_0$. FIC2 moves the tool to each scalar setpoint during preparation. At $t_a=5$ s the adaptive run initializes the requested effective angle at the current state. Correct-angle trials use a signed transfer for 400 ms before $t_a$. At the midpoint of the quintic motion, the command switches to hold with continuous reference position and nonzero measured tangential velocity. The same FIC2 preparation and switch produce the reference torque and reaction traces.

The sensing sweep adds seeded noise after the common 5 Hz estimate, then applies the additional sample delay. The full-information geometry is available to preparation, sensitivity probes, the FIC2 benchmark and scoring. After enable, AC2E2 uses the projected motion residual and IAC2E2 uses the Cartesian-momentum correction. Both use the same estimated tangent for reference conversion and estimated normal for force control.

## Local sensitivity and parameters

Let $J_{xz}$ be the ball-center Jacobian and $M$ the loaded seven-axis inertia. The two-coordinate mobility is $J_{xz}M^{-1}J_{xz}^{\mathsf T}$ and $\Lambda$ is its inverse. The five posture accelerations enter the common commanded dynamics. At each stationary pose, let $m=T^\mathsf T\Lambda T$, $c=T^\mathsf T\Lambda n$, $d_n=n^\mathsf T\Lambda^{-1}n$ and $b_d=k_p x_d$. The local rigid-contact predictions are

$$
G=\frac{f_d+c b_d}{m},\qquad
L_f=\frac{f_d c/m-b_d/d_n}{1+k_f}.
$$

The scan identifies accessible setpoints near both zeros. For the empirical slope, a fixed-angle positive and negative perturbation replaces the FIC2 geometry after $t_a$. Estimate the tangential acceleration slope over 60–160 ms and remove the known $-k_v\dot x-k_p x$ response. Take the matched difference of the mean actual reaction over the same window. Repeat with half the angle amplitude to check local sensitivity.

The motion and force gains are $k_p=100$, $k_v=22$, $k_f=2$ and $f_d=10$ N. AC2E2 uses $\gamma_A=3.99$ and IAC2E2 uses $\gamma_I=0.2$. The force-gradient comparison uses $\dot{\hat\theta}=-\kappa_F\hat L_f(f_m-f_d)$ with $\kappa_F=0.179$. The additional $G$-weighted motion update scales the AC2E2 rate by $\hat G/G_0$, with $G_0$ from the initial stationary pose. Both comparison rates use angle projection.

## Verification and results

The numerical checks cover the log duration, sample period, agreement of all initial joint positions with the launch pose to within 0.1 mrad, effective-angle initialization, force and motion equations, AC2E2 rate and prior sector. The metrics retain physical-step reaction extrema, the first contact-loss time, torque saturation, contact-point sliding distance and separate startup and post-enable windows. The direction proxy uses 0.2 mm of post-enable displacement or 2 mm/s of instantaneous speed. Angle settling is the first sample after which the signed error stays within $\pm0.05^\circ$ through the end of the run.

Three starts exceeded the 0.1 mrad matched-pose tolerance. Their tangential anchor shifts were 0.076–1.03 mm, and their first zero reactions occurred 3.1–4.2 ms after controller activation. The archived runs preserve those events, and the comparisons below use the repeats that met the initial-state criterion. [Startup deviations](../../results/ac2e2_iac2e2/ac2e2_startup_variants.json)

<!-- RESULTS -->

Ten configuration scans, 20 fixed-angle probes and 92 matrix entries completed. The matrix includes the nominal gain calibration. The minimum physical-step reaction was 9.65 N after enable and 9.73 N during the first second. Minimum stem clearance during full control was 20.7 mm. After enable there were 0 runs with contact loss, 0 torque-limited samples and 0 samples with angle projection. The maximum absolute joint torque during full control was 31.9 N·m.

### Sensitivity and angle identification

The average slow rates fitted to the two signs at the nominal hold were 2 s⁻¹ for AC2E2, 2 s⁻¹ for IAC2E2, and 2.05 s⁻¹ for the force-gradient comparison. Both sets of slopes below use a central difference of matched perturbations.

| Setpoint | $x_d$ (mm) | $G$, 0.25° | $G$, 0.125° | $L_f$, 0.25° | $L_f$, 0.125° |
| --- | --- | --- | --- | --- | --- |
| $x_d=0$ | 0 | 6.76 | 6.76 | 3.36 | 3.36 |
| $G>0$ | -40 | 2.29 | 2.29 | 6.29 | 6.29 |
| $G\approx0$ | -61.6 | -0.00268 | -0.00282 | 7.67 | 7.67 |
| $G<0$ | -90 | -2.86 | -2.86 | 9.31 | 9.31 |
| $L_f\approx0$ | 38.1 | 11.2 | 11.2 | -0.0159 | -0.0159 |

$G$ is in m/s²/rad and $L_f$ is in N/rad. The table gives the final angle and the time to enter and stay inside the tolerance band from $+0.25^\circ$. The solid and dashed curves show positive and negative initial angles.

| Setpoint | AC2E2 final (°) | IAC2E2 final (°) | AC2E2 settling (s) | IAC2E2 settling (s) |
| --- | --- | --- | --- | --- |
| $x_d=0$ | 0.000731 | 0.000615 | 0.886 | 0.804 |
| $G>0$ | 0.0418 | 0.000614 | 2.71 | 0.803 |
| $G\approx0$ | 0.254 | 0.000612 | — | 0.803 |
| $G<0$ | 1.91 | 0.000612 | — | 0.803 |
| $L_f\approx0$ | 6.37e-06 | 0.000617 | 0.519 | 0.804 |

The tangential-residual baseline retained its initial error near $G\approx0$ and the error grew at $G<0$. For the same positive initial angle, the force-gradient comparison ended at -2.99e-06° near $G\approx0$ and 0.25° near $L_f\approx0$. The $G$-weighted motion update ended at 0.0983° for $G<0$. IAC2E2 recovered the angle at both zeros.

![Angle response at the sensitivity zeros and on both sides of the tangential zero](../figures/ac2e2_iac2e2/angle_sensitivity.png)

[Sensitivity vector figure](../figures/ac2e2_iac2e2/angle_sensitivity.pdf)

### Calibrated-angle motion transient

The peaks include both signs of the velocity perturbation. Reaction and torque are relative to FIC2 at the same initial state and step. Each row gives the fitted reaction-difference slopes over the first 90 ms for negative and positive enable velocities, respectively.

| Setpoint | Step (µs) | Controller | Peak angle drift (°) | Peak reaction difference (N) | Peak torque difference (N·m) | Reaction slope (N/s) |
| --- | --- | --- | --- | --- | --- | --- |
| $x_d=0$ | 50 | AC2E2 | 0.453 | 0.0274 | 0.0227 | 0.223 / -0.23 |
| $x_d=0$ | 50 | IAC2E2 | 7.82e-05 | 5.23e-06 | 3.93e-06 | 2.52e-05 / -2.75e-05 |
| $x_d=0$ | 25 | AC2E2 | 0.453 | 0.0274 | 0.0227 | 0.223 / -0.23 |
| $x_d=0$ | 25 | IAC2E2 | 7.93e-05 | 5.3e-06 | 3.98e-06 | 2.61e-05 / -2.81e-05 |
| $L_f\approx0$ | 50 | AC2E2 | 0.424 | 0.000267 | 0.0563 | -0.00122 / 0.000255 |
| $L_f\approx0$ | 50 | IAC2E2 | 8.34e-05 | 3.59e-08 | 1.44e-05 | 2.86e-08 / 4.21e-07 |
| $L_f\approx0$ | 25 | AC2E2 | 0.424 | 0.000266 | 0.0563 | -0.00118 / 0.000232 |
| $L_f\approx0$ | 25 | IAC2E2 | 8.46e-05 | 3.62e-08 | 1.46e-05 | 3.5e-08 / 4.22e-07 |

The magnitudes of the measured enable velocities were 37.5 mm/s. The peak angle drifts at the nominal pose were 0.453° for AC2E2 and 7.82e-05° for IAC2E2. The AC2E2 reaction difference from FIC2 decreased from 0.0274 N at the nominal pose to 0.000267 N at the force-sensitivity zero. The maximum half-step reaction difference in the calibrated-angle trials was 0.000108 N, which provides a numerical scale for evaluating small reaction differences.

The AC2E2 rigid-contact initial slopes calculated at enable were 0.5 / -0.501 N/s at the nominal pose and -0.000166 / 0.000182 N/s at the force-sensitivity zero. Solid and dashed curves show positive and negative enable velocities, respectively.

![Calibrated-angle and FIC2 reaction comparison](../figures/ac2e2_iac2e2/calibrated_angle_locking.png)

[Calibrated-angle vector figure](../figures/ac2e2_iac2e2/calibrated_angle_locking.pdf)

### Force feedback, sensing noise and delay

The table uses the 50 µs data with an initial effective error of $+0.25^\circ$. Force RMS is the error from 10 N in the actual post-enable reaction.

| Setpoint | $k_f$ | Noise (N) | Delay (ms) | AC2E2 final (°) | IAC2E2 final (°) | AC2E2 force RMS (N) | IAC2E2 force RMS (N) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| $L_f\approx0$ | 0 | 0 | 0 | 6.37e-06 | 0.000618 | 3.64e-05 | 4.37e-05 |
| $L_f\approx0$ | 1 | 0 | 0 | 6.38e-06 | 0.000617 | 2.77e-05 | 2.89e-05 |
| $L_f\approx0$ | 2 | 0 | 0 | 6.37e-06 | 0.000617 | 2.75e-05 | 2.68e-05 |
| $L_f\approx0$ | 2 | 0.05 | 0 | 1.95e-05 | 0.000618 | 0.0799 | 0.0799 |
| $L_f\approx0$ | 2 | 0 | 5 | 6.37e-06 | 0.000618 | 2.78e-05 | 2.71e-05 |
| $L_f\approx0$ | 2 | 0.05 | 5 | -1.74e-05 | 0.000617 | 0.077 | 0.077 |
| $G\approx0$ | 0 | 0 | 0 | 0.246 | 0.000608 | 0.0982 | 0.0286 |
| $G\approx0$ | 1 | 0 | 0 | 0.252 | 0.000612 | 0.05 | 0.0151 |
| $G\approx0$ | 2 | 0 | 0 | 0.254 | 0.000612 | 0.0336 | 0.0105 |
| $G\approx0$ | 2 | 0.05 | 0 | 0.254 | 0.000613 | 0.0872 | 0.0809 |
| $G\approx0$ | 2 | 0 | 5 | 0.254 | 0.000613 | 0.0337 | 0.0109 |
| $G\approx0$ | 2 | 0.05 | 5 | 0.254 | 0.000613 | 0.0855 | 0.079 |

With combined noise and delay, the peak angle differences between the 50 and 25 µs runs were 9.79e-05 / 6.75e-07 / 1.01e-05 / 1.55e-06°, in the order AC2E2 and IAC2E2 at the tangential zero followed by both methods at the force zero. The metrics also retain actual and measured force, commands, joint torques, sliding distance, projection and the direction proxy.

[Configuration scan metrics](../../results/ac2e2_iac2e2/ac2e2_scan_metrics.json) · [Fixed-angle sensitivities](../../results/ac2e2_iac2e2/ac2e2_probes_metrics.json) · [Per-run metrics](../../results/ac2e2_iac2e2/ac2e2_paired_metrics.json)

### Angle recovery from $-20^\circ$ at the anchor

Both controllers hold the intrinsic reference at $x_d=0$. FIC2 prepares the same stationary contact state, then the adaptive controller starts at $t_a=5$ s with an effective angle error of $-20^\circ$. This case uses a $\pm20.5^\circ$ sector centered at the horizontal contact angle. The motion, force, and adaptation gains are those of the nominal hold.

| Controller | Angle error after 3 s (°) | Settling to $\pm1^\circ$ (s) | Settling to $\pm0.05^\circ$ (s) | Minimum reaction (N) | Force RMS error (N) |
| --- | ---: | ---: | ---: | ---: | ---: |
| AC2E2 | −0.0417 | 1.42 | 2.91 | 4.51 | 0.499 |
| IAC2E2 | −0.0582 | 1.58 | Outside band at 3 s | 4.53 | 0.515 |

The table uses the $50\,\mu\mathrm{s}$ runs and the 3 s interval after adaptation starts. Settling requires the remaining samples to stay inside the angle band. Both controllers retain contact and correct the initial error to within $0.06^\circ$. AC2E2 reaches the $\pm1^\circ$ band sooner in this anchor-hold test. The force dip follows the switch to the erroneous normal. Each controller hits the joint 4 torque-rate limit for one control sample at the switch. At $25\,\mu\mathrm{s}$ both controllers reach the $\pm1^\circ$ band at the same times as in the coarser runs. The largest angle-trace difference between steps is $1.19\times10^{-4}$ degrees, and the largest reaction-trace difference is 0.106 N.

![Angle error, tangential position error and force error after initialization at −20°](../figures/ac2e2_iac2e2/large_initial_angle.png)

[Vector figure](../figures/ac2e2_iac2e2/large_initial_angle.pdf) · [AC2E2 logs](../../results/ac2e2_iac2e2/ac2e2/angle/nominal/-20/) · [IAC2E2 logs](../../results/ac2e2_iac2e2/iac2e2/angle/nominal/-20/) · [Metrics for both physics steps](../../results/ac2e2_iac2e2/ac2e2_large_angle_metrics.json)

### Tracking with a $+15^\circ$ angle error and a 100 mm position error

FIC2 moves the tool to $x_t=-140$ mm during preparation. At $t_a=5$ s the reference steps to $x_d=-40$ mm and adaptation starts from the effective angle error $+15^\circ$. The measured initial position error $e_t=x_d-x_t$ is $+100$ mm. At the target, the measured tangential sensitivity is positive, $G=2.29$ m/s²/rad. Both controllers use the nominal gains and the same $\pm30^\circ$ angular sector. The evaluation extends from activation to 16 s, and the physics steps are 50 and 25 µs.

To reproduce just this case, source `scripts/simulation_env.sh` and run `python3 scripts/ac2e2_gazebo_matrix.py tracking` followed by `python3 scripts/ac2e2_gazebo_report.py tracking`.

The settling times below are measured from $t_a$ to the first sample after which the indicated errors stay within their bands through the end of the simulation. The simultaneous criterion requires both $|z|\le 1^\circ$ and $|e_t|\le 1$ mm.

| Controller | Angle (s) | Position (s) | Angle and position (s) | Physical-step reaction range (N) |
| --- | ---: | ---: | ---: | ---: |
| AC2E2 | 7.39 | 5.69 | 7.39 | 7.79–28.3 |
| IAC2E2 | 1.30 | 0.659 | 1.30 | 7.66–28.2 |

In the 50 µs runs both controllers maintain contact and reach both bands. IAC2E2 settles earlier in angle and position. The initial positive motion residual increases the AC2E2 angle error from $15^\circ$ to $20.7^\circ$ before recovery. The IAC2E2 correction starts toward the true angle. The reaction ranges include the initial reference step, which also triggers torque limiting in 15 AC2E2 samples and 14 IAC2E2 samples. The angle projection is inactive throughout both runs. The $25\,\mu\mathrm{s}$ runs give the same settling times to the 1 ms logging resolution. Halving the step changes the angle and position traces by at most $3.25\times10^{-4}$ degrees and $3.78\,\mu\mathrm{m}$, respectively. The peak change in the reaction traces is 0.217 N.

![Angle, tangential position and force errors during recovery from 15° and 100 mm](../figures/ac2e2_iac2e2/tracking_15deg_100mm.png)

[Vector figure](../figures/ac2e2_iac2e2/tracking_15deg_100mm.pdf) · [AC2E2 logs](../../results/ac2e2_iac2e2/ac2e2/tracking/15deg_100mm/) · [IAC2E2 logs](../../results/ac2e2_iac2e2/iac2e2/tracking/15deg_100mm/) · [Metrics for both steps](../../results/ac2e2_iac2e2/ac2e2_tracking_metrics.json)

<!-- END RESULTS -->

[Verification and metrics](../../scripts/ac2e2_gazebo_report.py) · [Plots](../../scripts/ac2e2_gazebo_plot.py) · [AC2E2 signals](../figures/ac2e2_iac2e2/ac2e2_signals.pdf) · [IAC2E2 signals](../figures/ac2e2_iac2e2/iac2e2_signals.pdf)

## Relation to the A1E2 comparison

In the ideal frictionless rigid-contact model the IAC2E2 effective error satisfies $\dot z=-\gamma_I fHz$ in the positive-contact sector. Hence the correct angle is invariant during a motion transient and the control law at that angle coincides with FIC2. For AC2E2, the initial angle rate at the true angle is $\gamma_A(u_f/f_d)r_t$. An initial motion residual drives angle drift. The corresponding rigid-contact reaction slope is $L_f\gamma_A r_t$ at the true-angle equilibrium force. Since the intrinsic reference enters $L_f$, the angle separation can persist at a force-sensitivity zero while the first-order force separation disappears. The same motion-residual versus momentum mechanism underlies the earlier Cartesian-reference result. A same-information momentum observer can also preserve the correct angle, so this comparison identifies the advantage over the specified motion-residual baseline. [Earlier AC1E2/IAC1E2 runs](ac1e2-iac1e2-comparison.md)
