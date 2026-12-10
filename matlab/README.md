# U1 planar FR3 rigid-contact simulations

[English](README.md) | [简体中文](README.zh-CN.md)

## Quick start

From the workspace root, run [the seven cases](run_iac2e2.m) with MATLAB, Python 3, NumPy, Matplotlib and LaTeX on the system path. ROS and Gazebo are independent of this run.

```bash
cd matlab
matlab -batch "run_iac2e2"
```

Each run replaces the seven traces and `metrics.csv` in `results/matlab/iac2e2/data/` relative to the workspace root. The sibling `figures/` directory contains `rigid_comparison_u1.pdf` and `rigid_parameter_locking_u1.pdf`, showing the first 6 s.

## Model and control

The [planar FR3 model](models/fr3_planar_source.json) starts in rigid contact with a plane inclined at 4°. The tangential speed starts at 30 mm/s. The normal force target is 10 N. The tangential reference is 40 mm or 40 + 12 sin(t) mm, with time in seconds.

The IAC projects momentum onto the fixed initial tangent. Four cases compare force gains 0 and 2 for both references with an initial angle error of −8°. Three sinusoidal cases start with zero angle error and compare FIC, IAC and AC at gain 2.

## Configuration and verification

[The simulation](src/iac2e2_simulation.m) defines the cases and calls ode45 for 16 s with output every 2 ms. The model and helper functions come from hmfc commit `b1e0209`. To run only the numerical tests from MATLAB in this directory, use `addpath('src'); metrics = iac2e2_simulation();`. To redraw existing traces, run `python3 scripts/make_figures.py`.

MATLAB R2026b Update 1 passed all seven cases, including force bounds, dynamics residuals and IAC parameter locking. All eight CSV files matched the archived U1 files byte for byte. In the sinusoidal gain test, peak absolute force error fell from 2.34 N to 0.743 N. In the locking test, IAC followed FIC while the AC angle error peaked at 1.82°.
