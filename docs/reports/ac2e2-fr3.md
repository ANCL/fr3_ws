# AC2E2 intrinsic-reference simulation on FR3

[English](ac2e2-fr3.md) | [简体中文](zh-cn/ac2e2-fr3.md)

AC2E2 tracks signed displacement along a horizontal contact surface and regulates the normal reaction. The controller uses scalar reference derivatives, a joint state and a scalar force estimate. The operating frame is the base $x$–$z$ plane, with angles measured from $+x$ toward $+z$ and positive reaction upward.

## Quick start

From the built task worktree, start a small angle-error test at the measured tangential-sensitivity zero. Gazebo stays open after the 8 s log is written. Choose a fresh output directory.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-ac2e2-sphere.launch.py gui:=true \
    intrinsic_setpoint_m:=-0.06164 initial_angle_deg:=0.25 \
    output_dir:="$PWD/results/ac2e2_gui"
```

The tool moves from its contact anchor to the setpoint. At 5 s the controller starts the selected angular update from $+0.25^\circ$.

To run the $-20^\circ$ case in the GUI, use `intrinsic_setpoint_m:=0`, `initial_angle_deg:=-20`, and `intrinsic_sector_deg:=20.5` in the quick-start command with a fresh output directory.

To run the $+15^\circ$ and 100 mm tracking case, use `intrinsic_setpoint_m:=-0.04`, `intrinsic_initial_position_error_m:=0.1`, `initial_angle_deg:=15`, `intrinsic_sector_deg:=30`, and `duration_s:=16` in the quick-start command with a fresh output directory.

## Running and cases

The verified environment uses ROS 2 Jazzy, Gazebo Harmonic 8.15.0 and libfranka 0.18.2. The launch starts the analytic contact plugin and ros2_control in Gazebo, bridges `/clock`, and activates the joint state broadcaster and controller after the robot spawns.

The headless runner exits after the completion marker. The matrix runs this controller independently and keeps each case in its own directory. The default physics step is 50 µs. Repeat runs at 25 µs use the same 1 ms control and log period.

```bash
python3 scripts/fic1_run.py --ac2e2 --intrinsic-setpoint-m=-0.06164 \
    --initial-angle-deg=0.25 --output results/ac2e2_example
python3 scripts/ac2e2_gazebo_matrix.py paired --prefix ac2e2/
```

| Case family | Settings |
| --- | --- |
| Nominal hold and sensitivity test | Stationary anchor, both sides of $G=0$, $G\approx0$ and $L_f\approx0$. Both angle signs at $0.25^\circ$, with $0.125^\circ$ repeats at the nominal hold and both zeros. |
| Calibrated-angle transient | True effective angle at enable and positive or negative actual tangential velocity. Nominal hold and the force-sensitivity zero, at both physics steps. |
| Large initial angle error | Hold at the anchor $x_d=0$, initialize at $-20^\circ$ at 5 s, and use a $\pm20.5^\circ$ prior at both physics steps. |
| Large initial position error | Switch from the −140 mm preparation point to the −40 mm target at 5 s and enable adaptation with a $+15^\circ$ error. Record through 16 s. |
| Force feedback and measurement | Each sensitivity zero with $k_f=0,1,2$, seeded 0.05 N standard deviation and 5 ms additional delay. The matrix includes matched noise and delay at both steps. |

[Case settings](../../src/fr3_hmfc/config/ac2e2-paired-cases.json) · [Batch runs](../../scripts/ac2e2_gazebo_matrix.py) · [Run data](../../results/ac2e2_iac2e2/ac2e2/)

## Arm and contact

| Item | Implementation |
| --- | --- |
| Robot and tool | Seven torque-controlled FR3 joints. The 150 g tool has a 20 mm sphere with its center 80 mm along flange-local $+z$. |
| Contact | The analytic contact plugin applies $f=\max(0,k\delta-d\dot p_z)$ during positive penetration, at a plane height of 200 mm. It uses $k=10^6$ N/m and $d=10^3$ N·s/m. The scene is frictionless and begins with a 9.98 N preload. |
| Task and posture | The controller maps the ball-center $x,z$ accelerations and five posture accelerations through the full seven-joint dynamics. The posture loop holds joints 1, 3, 5, 6 and 7. |
| Signals | State and torque commands use ros2_control. `Fic1Hardware` reports scalar $f_m$ from the loaded-model wrench estimate with the common 5 Hz filter. The scripted noise is added to that estimate before the additional sample delay. The Gazebo contact plugin logs physical reaction and the contact-point tangential travel. |

[Sphere geometry and backend](sphere-tool.md) · [Scene parameters](../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml)

## Interface and controller

At the start of the controller, the sphere center defines $p_0$. A smooth scalar transfer brings the robot to the setpoint. The enable time is $t_a=5$ s. FIC2 governs the common preparation segment. A signed 400 ms reference transfer produces the actual velocity before enable in the calibrated-angle tests.

For $T(\theta)=(\cos\theta,\sin\theta)^\mathsf T$ and $n(\theta)=(-\sin\theta,\cos\theta)^\mathsf T$, the shared command is

$$
b_d=\ddot x_d+k_v\dot x_d+k_px_d,\qquad
u_p=T(\theta_g)b_d-k_v\dot p-k_p(p-p_0),\qquad
u_f=f_d+k_f(f_d-f_m).
$$

The torque includes the force input $-J_{xz}^\mathsf T n(\theta_g)u_f$. The projected angle state is $\hat\theta_A$. With $k_p=\lambda\nu$ and $k_v=\lambda+\nu$, its interior update is $\dot{\hat\theta}_A=\gamma_A(u_f/f_d)[\dot x_d+\lambda x_d-T(\hat\theta_A)^\mathsf T(\dot p+\lambda(p-p_0))]$. The discrete projection keeps the angle within the configured sector. The comparison also runs force-gradient and $G$-weighted updates with the same motion and force laws.

## Parameters and build

The experiment uses $k_p=100$, $k_v=22$, $f_d=10$ N, $k_f=2$ and a $\pm3^\circ$ prior by default. Gains are shared across repeated setpoints after nominal hold calibration. The first second blends the motion and force commands into the active control law. A fresh launch applies argument changes. Rebuild `fr3_hmfc` after C++ changes.

```bash
./scripts/build.sh
source scripts/simulation_env.sh
```

[Launch entry](../../src/fr3_hmfc/launch/cartesian-ac2e2-sphere.launch.py) · [Shared configuration](../../src/fr3_hmfc/config/cartesian-intrinsic-sphere.yaml) · [Controller implementation](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp)

## Verification and results

The verifier checks timing, complete finite data, the requested effective initial angle, reference conversion, force composition and the relation $\theta_g=\hat\theta+\beta$. Metrics report startup, full-control and post-enable windows, including the physical-step force extrema, contact loss, saturation, angle convergence and sliding distance. The plotting script writes a vector panel in each run directory. The comparison report presents the measured sensitivity and the FIC2 and step-size differences.

The nominal positive-velocity trial below uses a dotted vertical line at the end of startup blending and a dashed line at estimator enable. The torque panel includes backend gravity compensation.

![Position, velocity, reaction, acceleration, angle, torque and joint states](../figures/ac2e2_iac2e2/ac2e2_signals.png)

[Vector figure](../figures/ac2e2_iac2e2/ac2e2_signals.pdf) · [Paired results](ac2e2-iac2e2-comparison.md) · [Verification](../../scripts/ac2e2_gazebo_report.py) · [Plotting](../../scripts/ac2e2_gazebo_plot.py)

[Full signals for the −20° case](../../results/ac2e2_iac2e2/ac2e2/angle/nominal/-20/5e-05/ac2e2_signals.pdf)

[Full signals for the 15° and 100 mm case](../../results/ac2e2_iac2e2/ac2e2/tracking/15deg_100mm/5e-05/ac2e2_signals.pdf)
