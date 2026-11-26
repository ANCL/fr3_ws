# FR3 exp020 IAC1E2 friction robustness at zero tangential displacement

[English](iac1e2-exp020-friction.md) | [简体中文](zh-cn/iac1e2-exp020-friction.md)

This study builds on [exp020 zero-displacement force regulation](iac1e2-exp020-regulation.md) and compares three friction settings under matched tangential disturbances. The software EE's X/Y reference, tool orientation reference, **4 N** normal force target, and **0°** initial effective angle are identical. The disturbance excites measurable shear so the runs can reveal how friction affects normal force and angle estimation.

## Quick start

Run from the built experiment worktree. Gazebo remains open after the 12 s recording.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-regulation.launch.py gui:=true friction_mu:=0.5 tangent_disturbance:=1.5 output_dir:="$PWD/results/iac1_tracking_exp020/friction_gui_$(date +%Y%m%d_%H%M%S)"
```

## Headless runs and plots

The three main runs use a 50 μs physics step and the refinement uses 25 μs. The controller and logging intervals are both 1 ms. Specify disturbance magnitude in N.

```bash
root="$PWD/results/iac1_tracking_exp020/friction_repeat_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0   --tangent-disturbance 1.5 --output "$root/mu00"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.2 --tangent-disturbance 1.5 --output "$root/mu02"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.5 --tangent-disturbance 1.5 --output "$root/mu05"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.5 --tangent-disturbance 1.5 --physics-step 0.000025 --output "$root/mu05_half"
python3 scripts/iac1e2_exp020_friction_report.py "$root"
```

## Contact and controller

- The sphere diameter is 15 mm and the plane height is 165 mm. Flange offsets to the sphere center and software EE are 235.5 mm and 103.4 mm. All cases use the same tool model, vertical initial pose, 1 N preload, and 0.5 s normal force ramp.
- The plugin retains the normal spring–damper law. During contact, it integrates elastic shear displacement at the lowest sphere point from the local tangential velocity, including rotation. The tangential stiffness is $2.00\times10^3$ N/m. A trial force above $\mu f_n$ is projected to the Coulomb disk, then the elastic state is updated. The state clears on contact loss. The moment from friction uses the sphere's surface contact point.
- Apply a **1.5 N** peak disturbance at the sphere center along base (+X) at simulation time **3–5 s**, and along (-X) at **7–9 s**. Each pulse uses 0.25 s smooth loading and unloading. The disturbance profile is identical across cases.
- The controller and gains come from zero-displacement regulation. The estimated signed vertical force supplies feedback. The contact plugin separately logs the normal reaction, both friction components, disturbance, peak friction utilization per log interval, and slip time. Friction coefficients **0, 0.2, and 0.5** and tangential stiffness are simulation settings. Hardware friction and payload remain to be calibrated.

[Contact model](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [Launch entry point](../../src/fr3_hmfc/launch/cartesian-iac1e2-exp020-regulation.launch.py) · [Analysis and plotting](../../scripts/iac1e2_exp020_friction_report.py)

## Validation and results

The checker verifies the matched disturbance history, continuous contact, constant tangential references, and the Coulomb bound. It reports normal force errors during and after excitation, tangential drift, tool tilt, effective angle, and torque limiting. The refinement is aligned to the main run in simulation time.

The limits are 0.4 N for normal force error during excitation and 0.1 N after unloading from 11 s. The run must maintain contact, stay within 5 mm of the tangential reference and 0.25° of vertical, respect the exp020 effective-angle limit of 25°, and avoid torque limiting.

### 1.5 N disturbance

| Friction coefficient | Peak friction (N) | Peak force error during excitation (N) | Peak tangential drift (mm) | Peak effective angle magnitude (°) | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| 0 | 0 | 1.94 | 13.2 | 6.98 | Combined force, pose, or state guard at about 3.35 s, with 2.86° tilt in the final sample |
| 0.2 | 0.784 | 1.42 | 9.54 | 25.0 | Slipped for 0.358 s and hit the effective-angle guard at about 4.68 s |
| 0.5 | 1.46 | 0.0983 | 0.495 | 1.54 | Completed 12 s without slip and met the criteria |

The μ = 0.5 runs passed at both steps. The peak difference in the normal reaction between 25 μs and 50 μs was (1.14\times10^{-5}) N. Peak tool tilt was 0.122° and the peak force error after unloading was 0.00143 N. Contact shear offset most of the applied tangential load at higher friction. These observations apply to the fixed references, disturbance profile, and contact settings used here.

A guard stop returns a run error. The report reads the retained pre-stop data and controller log for comparison. [1.5 N results and comparison](../../results/iac1_tracking_020/friction/friction_comparison.json) · [Comparison plots](../../results/iac1_tracking_020/friction/friction_comparison.pdf)

### 0.2 N disturbance

Set the disturbance to `0.2` in the same commands and use a separate output directory for the three coefficients. Omit the step refinement for these cases. The report reads the three main runs.

| Friction coefficient | Peak friction (N) | Peak force error during excitation (N) | Peak tangential drift (mm) | Peak tool tilt (°) | Outcome |
| --- | ---: | ---: | ---: | ---: | --- |
| 0 | 0 | 0.248 | 2.37 | 0.581 | Completed 12 s and exceeded the 0.25° attitude criterion |
| 0.2 | 0.195 | 0.0131 | 0.0659 | 0.0162 | Completed 12 s and met the criteria |
| 0.5 | 0.195 | 0.0131 | 0.0659 | 0.0162 | Completed 12 s and met the criteria |

Both nonzero-friction cases stayed in the sticking regime and had nearly identical elastic shear responses. Their main differences from the frictionless run were in attitude and normal force error during excitation. [0.2 N results and comparison](../../results/iac1_tracking_020/friction/lower/friction_comparison.json) · [Comparison plots](../../results/iac1_tracking_020/friction/lower/friction_comparison.pdf)

Each run saves controller data in `regulation.csv` and contact physics data in `contact.csv`. Individual PDFs include force and adaptation, position and velocity, and seven-joint responses.
