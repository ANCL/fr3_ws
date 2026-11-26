# IAC1E2 FR3 −20° Gazebo and MATLAB comparison

[English](iac1e2-gazebo-matlab.md) | [简体中文](zh-cn/iac1e2-gazebo-matlab.md)

The two simulations use the same preloaded spherical tool, −20° effective normal error, and $k_f=1$. This comparison measures the difference between Gazebo with compliant contact and the loaded two-axis MATLAB rigid-contact ODE. [Gazebo guide](iac1e2-fr3-20deg.md) · [MATLAB guide](../../../hmfc/docs/iac1e2-fr3-20deg.md)

## Quick start

Place the built `fr3_ws` and the `hmfc` repository in the same parent directory. Run from the `fr3_ws` root with MATLAB and NumPy. Plotting uses Matplotlib and LaTeX.

```bash
source scripts/simulation_env.sh
run="$PWD/results/iac1e2_reproduction"
python3 scripts/fic1_run.py --iac1e2 --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1e2 --physics-step 0.000025 --output "$run/half_step"
matlab -batch "addpath('../hmfc/src'); iac1e2_simulation('$run/reference');"
python3 scripts/iac1e2_verify.py --run "$run/gazebo" --half-step "$run/half_step" --ode "$run/reference/iac1e2_ode.csv"
python3 scripts/fic1_sphere_plot.py --run "$run/gazebo" --iac1e2-ode "$run/reference/iac1e2_ode.csv" --figures "$run/figures"
```

## Models and interfaces

[Shared initial state, reference and controller settings](iac1e2-fr3-20deg.md)

Gazebo actuates all seven joints and uses posture feedback on five of them. Its sphere starts 9.98 μm below the rigid-model center height to establish spring preload. It feeds back the signed vertical component of a filtered external-wrench estimate at 1 ms intervals. Initializing the filter from the configured preload makes its starting value independent of filter warm-up time before activation. MATLAB integrates joints 2 and 4 in an exact planar reduction with the other joints fixed and solves the force feedback and rigid reaction simultaneously. The ODE uses a 2 ms output grid, an adaptive solver with a maximum 0.01 s step, and the same preload-to-control blend.

## Comparison method and acceptance

Time zero is controller activation on each platform. Both traces are in the base frame at the sphere center. The verifier checks the tool data, gains, initial angle and reference, then interpolates MATLAB signals at Gazebo timestamps. Force differences use the Gazebo contact plugin's physics-step minima and maxima in each interval. Joint overlays use physical FR3 indices 2 and 4 and the total torque including gravity.

The comparison follows the IAC1 settled-window limits of 1 mm for position and 5 mm/s for velocity from 8 s, and 0.5 N for force and 1° for angle from 2 s. Each run must keep contact, stay inside joint, torque and clearance bounds, and settle within ±1° by 2 s. The initial force estimate must be within 0.25 N of the preload. The verifier checks the force command against the measured force and both components of the estimated normal. The peak changes allowed on halving the physics step are 0.1 mm in position and 0.1° in effective angle. [Verifier](../../scripts/iac1e2_verify.py)

## Results

| Maximum across samples | 50 μs vs. MATLAB | 25 μs vs. MATLAB |
| --- | ---: | ---: |
| Position difference, full run (mm) | 11.9 | 11.9 |
| Velocity difference, full run (mm/s) | 26.9 | 26.9 |
| Reaction difference, full run (N) | 0.766 | 0.766 |
| Effective-angle difference, full run (°) | 0.317 | 0.318 |
| Position difference from 8 s (μm) | 15.6 | 15.7 |
| Velocity difference from 8 s (μm/s) | 9.2 | 9.2 |
| Reaction difference from 2 s (N) | 0.0503 | 0.0503 |
| Effective-angle difference from 2 s (°) | 0.0501 | 0.0502 |

Both Gazebo runs maintained contact for 36 s, recorded 36,001 controller samples and applied every torque without limiting. Halving the physics step changed position by at most 3.21 μm and effective angle by 0.00257°. The force estimate at activation was 10 N at 50 μs and 9.98 N at 25 μs.

The 50 μs effective angle stayed within ±1° from 1.54 s and the rigid ODE from 1.48 s. The largest motion differences occur during startup, when the Gazebo posture coordinates can move and contact is compliant. The Gazebo reaction spans 9.5–10.1 N, while the rigid ODE spans 9.98–10.3 N. After the startup blend, the main run uses up to 0.29 N of direct force correction. From 2 s onward the estimated force differs from the applied force by at most 0.0111 N. The final Gazebo tangential tracking error is 3.12 μm.

![Measured and modeled normal force](../figures/iac1e2_fr3_20deg_comparison/iac1e2_contact_force.png)

Programs and data for this comparison include the [verification script](../../scripts/iac1e2_verify.py), [run metrics and hashes](../../results/iac1e2_fr3_20deg/iac1e2_comparison.json), [50 μs controller data](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_controller.csv), [50 μs contact data](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_contact.csv), [25 μs controller data](../../results/iac1e2_fr3_20deg/half_step/iac1e2_controller.csv), [25 μs contact data](../../results/iac1e2_fr3_20deg/half_step/iac1e2_contact.csv), and [MATLAB ODE data](../../../hmfc/results/iac1e2_fr3_20deg/iac1e2_ode.csv).
