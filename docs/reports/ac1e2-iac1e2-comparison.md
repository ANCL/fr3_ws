# Paired FR3 comparison of AC1E2 and IAC1E2

[English](ac1e2-iac1e2-comparison.md) | [简体中文](zh-cn/ac1e2-iac1e2-comparison.md)

The −20° pair compares correction of an initial normal error. The 0° pair measures the drift from a correct estimate during motion correction, with direct-force-feedback FIC1 as a reference for the contact reaction. [AC1E2 guide](ac1e2-fr3.md) · [IAC1E2 guide](iac1e2-fr3-20deg.md)

## Quick start

Run from the built FR3 workspace with `hmfc` beside it. Choose a fresh output directory. The headless runner stops each Gazebo session after 36 s. Use the individual guides to keep the GUI open.

```bash
source scripts/simulation_env.sh
root="$PWD/results/ac1e2_iac1e2_repeat"
for mode in ac1e2 iac1e2; do
    python3 scripts/fic1_run.py "--$mode" --initial-angle-deg -1 --stationary-reference \
        --output "$root/calibration_final/$mode"
done
for step in gazebo half_step; do
    physics_step=0.00005
    if [ "$step" = half_step ]; then physics_step=0.000025; fi
    for mode in ac1e2 iac1e2; do
        for angle in 0 -20; do
            python3 scripts/fic1_run.py "--$mode" --initial-angle-deg "$angle" \
                --physics-step "$physics_step" --output "$root/${mode}_${angle#-}deg/$step"
        done
    done
    python3 scripts/fic1_run.py --fic1-force-feedback --physics-step "$physics_step" \
        --output "$root/fic1_0deg/$step"
done
matlab -batch "addpath('../hmfc/src','scripts'); ac1e2_ode('$root',5.5151569595933072)"
python3 scripts/ac1e2_verify.py --root "$root"
python3 scripts/ac1e2_pair_plot.py --root "$root" --figures "$root/figures"
```

## Shared model and controller

The FR3 carries a 20 mm radius sphere against a horizontal frictionless contact surface. Both controllers start at the same stationary configuration with 9.98 N preload. The reference starts 100 mm ahead of the ball center and moves a further 200 mm over 36 s. The controls share $k_p=25$, $k_v=22$, $k_f=1$, the first-second startup blend, the 5 Hz force estimate and joint torque limits.

The initial effective angles are matched. In the horizontal plane the signed angle errors are $z_A=\hat\theta_A$ and $z_I=\bar\theta$. The FIC1 reference uses the true vertical normal with the same force feedback and startup blend.

## Gain calibration

At the stationary initial configuration, let $J_{xz}$ be the translational Jacobian in base $X/Z$ and $S=J_{xz}M^{-1}J_{xz}^{\mathsf T}$. With zero normal acceleration, the tangential inertia is $m_*=(S_{xx}-S_{xz}^2/S_{zz})^{-1}=1.47$ kg. The five posture coordinates remain under feedback. With $a=\gamma_I f_d=2$ and $\nu=11+\sqrt{96}$, the match gives $\gamma_A=m_*a(\nu-a)/f_d=5.52$.

The calibration runs hold the tangential reference at 0.450 m, inject −1° at 2 s, and fit the log angle magnitude over 2.5–3.5 s. The formal runs use the same frozen gain for both AC1E2 initial angles and use the estimators from activation.

## Verification

The Gazebo runs use a 1 ms control and logging interval and 50 or 25 μs physics steps. The independent MATLAB R2026b ODE imports the same loaded URDF with Robotics System Toolbox. It integrates all seven joints, imposes zero normal acceleration at the ball center, and solves the rigid reaction and instantaneous force feedback together. It uses the exact effective-angle dynamics for IAC1E2 and event-based interval projection for AC1E2. Gazebo resolves compliant contact and uses the sampled, filtered force. Both use the same gains and startup trajectory.

All traces use elapsed simulation time from controller activation. The verification checks contact, tool clearance, joint limits, torque limiting, update equations and the commanded force components. The step comparison checks maxima of 0.1 mm for ball-center position and 0.1° for effective angle. The ODE comparison checks 1 mm and 5 mm/s for position and velocity after 8 s, and 0.5 N and 1° for reaction and effective angle after 2 s. It uses the physical-step reaction extrema for reaction error. The startup metrics are reported over the full trajectory.

[MATLAB ODE](../../scripts/ac1e2_ode.m) · [Verification](../../scripts/ac1e2_verify.py) · [Plotting](../../scripts/ac1e2_pair_plot.py)

## Paired results

The fitted rates were 1.97 s⁻¹ for AC1E2 and 2.00 s⁻¹ for IAC1E2, a 1.63% difference.

### −20° initial error

The settling time is the first sample from which the angle stays within ±1° through 36 s. Overshoot is the maximum positive angle after crossing zero.

| Method and step | At 0.25 s (°) | At 1 s (°) | At 2 s (°) | Stays within ±1° (s) | Overshoot (°) |
| --- | ---: | ---: | ---: | ---: | ---: |
| AC1E2, 50 μs | -10.9 | -1.15 | -0.107 | 1.06 | 0.000365 |
| AC1E2, 25 μs | -10.9 | -1.15 | -0.107 | 1.06 | 0.000365 |
| AC1E2, ODE | -10.9 | -1.16 | -0.105 | 1.07 | 2.48e-11 |
| IAC1E2, 50 μs | -12.2 | -2.91 | -0.404 | 1.54 | 7.27e-05 |
| IAC1E2, 25 μs | -12.2 | -2.91 | -0.404 | 1.54 | 7.46e-05 |
| IAC1E2, ODE | -12.3 | -2.92 | -0.405 | 1.55 | 0 |

AC1E2 settled 0.48 s earlier at both physics steps. IAC1E2 had the smaller positive overshoot in both runs.

![Signed angle error](../figures/ac1e2_iac1e2_paired/negative_initial_angle.png)

### 0° initial error

Reaction metrics align the contact plugin signals by time from activation, using $\Delta f=f-f_{\mathrm{FIC1}}$. The figure also shows filtered feedback $f_m$.

| Method and step | Peak angle drift (°) | Full peak / RMS (N) | First-second peak (N) | Later peak (N) |
| --- | ---: | ---: | ---: | ---: |
| AC1E2, 50 μs | 11.9 | 0.626 / 0.0754 | 0.626 | 0.331 |
| AC1E2, 25 μs | 11.9 | 0.626 / 0.0754 | 0.626 | 0.331 |
| AC1E2, ODE | 11.9 | 0.613 / 0.075 | 0.613 | 0.343 |
| IAC1E2, 50 μs | 0.000725 | 6.46e-05 / 1.15e-05 | 6.45e-05 | 6.46e-05 |
| IAC1E2, 25 μs | 0.000745 | 6.63e-05 / 1.18e-05 | 6.63e-05 | 6.63e-05 |
| IAC1E2, ODE | 0 | 0 / 0 | 0 | 0 |

Halving the physics step changed the 0° reaction traces by up to 0.118 N, with the largest change in the first second. The IAC1E2–FIC1 difference is smaller than this step sensitivity. The AC1E2–FIC1 difference is visible at both steps.

![Angle drift, filtered feedback and reaction difference](../figures/ac1e2_iac1e2_paired/zero_initial_angle.png)

[−20° vector figure](../figures/ac1e2_iac1e2_paired/negative_initial_angle.pdf) · [0° vector figure](../figures/ac1e2_iac1e2_paired/zero_initial_angle.pdf)

### Physics-step and MATLAB checks

The table shows peak differences between the 50 μs run and MATLAB, as full run / acceptance window.

| Case | Position (mm) | Velocity (mm/s) | Reaction (N) | Angle (°) |
| --- | ---: | ---: | ---: | ---: |
| AC1E2 0° | 0.14 / 0.01 | 0.652 / 6.55e-05 | 0.254 / 0.000801 | 0.0469 / 0.00396 |
| AC1E2 −20° | 0.0227 / 0.01 | 0.165 / 6.55e-05 | 0.254 / 0.00376 | 0.0243 / 0.00198 |
| IAC1E2 0° | 0.0227 / 0.0156 | 0.165 / 0.00115 | 0.254 / 0.00284 | 0.000725 / 0.000382 |
| IAC1E2 −20° | 0.051 / 0.0156 | 0.174 / 0.00115 | 0.254 / 0.00535 | 0.0288 / 0.00117 |
| FIC1 0° | 0.0227 / 0.0152 | 0.165 / 0.00109 | 0.254 / 0.00281 | 0 / 0 |

All five cases at both steps passed the contact, joint, clearance, final-force and ODE checks, with zero torque-limited samples. Halving the step changed position by up to 4.25 μm and angle by up to 0.00295°. The AC1E2 0° peak reaction of 10.6 N exceeds the 10.5 N ceiling used in the earlier FIC1 guide.

- AC1E2 0° · [50 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/ac1e2_0deg/ode/ac1e2_ode.csv)
- AC1E2 −20° · [50 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/ac1e2_20deg/ode/ac1e2_ode.csv)
- IAC1E2 0° · [50 μs controller](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/ode/iac1e2_ode.csv)
- IAC1E2 −20° · [50 μs controller](../../results/ac1e2_iac1e2_paired/iac1e2_20deg/gazebo/iac1e2_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/iac1e2_20deg/gazebo/iac1e2_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/iac1e2_20deg/half_step/iac1e2_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/iac1e2_20deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/iac1e2_20deg/ode/iac1e2_ode.csv)
- FIC1 0° · [50 μs controller](../../results/ac1e2_iac1e2_paired/fic1_0deg/gazebo/fic1_controller.csv) · [50 μs contact](../../results/ac1e2_iac1e2_paired/fic1_0deg/gazebo/fic1_contact.csv) · [25 μs controller](../../results/ac1e2_iac1e2_paired/fic1_0deg/half_step/fic1_controller.csv) · [25 μs contact](../../results/ac1e2_iac1e2_paired/fic1_0deg/half_step/fic1_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/fic1_0deg/ode/fic1_ode.csv)

[Verification, configuration and data hashes](../../results/ac1e2_iac1e2_paired/comparison.json)
