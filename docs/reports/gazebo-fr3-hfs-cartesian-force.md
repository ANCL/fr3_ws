# Cartesian force control in gazebo-fr3-hfs

[English](gazebo-fr3-hfs-cartesian-force.md) | [简体中文](zh-cn/gazebo-fr3-hfs-cartesian-force.md)

HFS starts from the hardware Run 12 pose with 0.100 mm sphere clearance and the original 20 mm Cartesian workspace limit. The 60 mm run is retained as a comparison trial.

## Quick start

Run in the built workspace. Gazebo starts the experiment automatically and keeps the window open after the controller reaches its terminal phase. Close Gazebo or press Ctrl+C to end the simulation.

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-force-gui"
```

Use `case:=run12` for the 10 N hardware comparison.

```bash
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py case:=run12 gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-force-run12-gui"
```

[Launch file](../../src/fr3_hmfc/launch/cartesian-force-hfs.launch.py) · [Default controller settings](../../src/fr3_hmfc/config/cartesian-force-hfs.yaml) · [Run 12 force reference](../../src/fr3_hmfc/config/cartesian-force-hfs-run12.yaml)

## Model and contact

| Item | Simulation setting |
| --- | --- |
| Runtime | ROS 2 Jazzy, Gazebo Harmonic 8.15.0, and Pinocchio 4.1.0. |
| Robot and tool | Seven-axis FR3, official Franka Hand with fixed fingers, and a rigid spherical tip of diameter 25 mm. The software end effector is 103 mm along flange +Z, and the sphere center is 179 mm along the same axis. |
| Table and initial state | Both current cases use the Run 12 initial joint angles and a 0.60 m × 0.55 m horizontal table at approximately 214 mm in world Z. The initial sphere clearance is 0.100 mm with zero preload. Historical runs used other initial poses and clearances. |
| Contact law | With penetration $\delta>0$, Gazebo applies an upward normal reaction $F_n=\max(0,k\delta-cv_z)$ through the sphere center. The stiffness is $10^6$ N/m and the damping is $10^3$ N·s/m. The tangential disturbance and friction coefficient are zero. |
| Timing | Gazebo physics step of 50 µs, controller manager configured at 5 kHz (1 kHz for the earlier baseline), contact CSV logged at about 1 kHz, and controller telemetry recorded at a median interval of 20 ms. |

[HFS model and initial pose](../models/gazebo-fr3-hfs.md) · [Analytic contact parameters](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) · [Contact system](../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## Interfaces and control

The current launch loads `fr3_contact_controller/CartesianForceController` from `contact-control-franka-ros2` at `24c5091`. The archived 2 N runs used `fr3_joint_controller/CartesianForceController` at `ff2153e`. The controller captures the seven joint angles on activation and uses joint PD to hold them during taring. It requires 250 ms of continuous stationary samples within a 2 s timeout. It then enters `force_control`, blending joints 2 and 4 from their last hold effort to Cartesian force control over 150 ms. The other five joints keep their activation angles. Contact confirmation takes 30 ms above the 0.5 N threshold. The integrator starts after confirmation and the transition closes. Both HFS cases use gains of 0.2 and 0.5, a 20 mm/s vertical-speed guard, and explicitly specified tool transforms. [Controller source](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp) · [HFS parameters](../../src/fr3_hmfc/config/cartesian-force-hfs.yaml)

The HFS launch selects `fr3_hmfc/HfsHardware`. Its dynamics and gravity compensation include the fixed assembly. Its residual-based wrench estimate uses a 5 Hz filter. The `fr3_tcp` export converts that estimate to Franka’s robot-on-environment sign convention in stiffness frame axes. The controller transforms it to the base frame, reverses the Z sign, and subtracts its tare offset to obtain positive compression $\hat F$. The analytic reaction $F_n$ is logged separately at the sphere and provides a direct comparison with the filtered estimate. [HFS hardware backend](../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

| Signal | Data |
| --- | --- |
| `fr3_joint1` through `fr3_joint7` | Position and velocity states and seven claimed effort command interfaces. |
| `fr3_tcp/force.x`, `force.y`, `force.z` | Force estimated in the stiffness frame. |
| `/cartesian_force_controller/force_tracking` | Phase, force reference, estimated force, compression command, end-effector X and Z, seven effort commands $u_i$ before backend gravity compensation, end-effector Z velocity, and its speed guard. |
| `/joint_states` | Seven joint positions, velocities, and projected Gazebo joint effort states $\tau_i$. |
| `/clock`, `contact.csv` | Simulation time, sphere-center position and velocity, and analytic contact reaction, including the maximum over each logging interval. |

## Build and record

Before the first run, initialize the submodules using `git submodule update --init --recursive` and build with `./scripts/build.sh`. The launch reads the HFS initial pose for both spawning and the controller's startup check, then writes the resolved ROS parameters and generated model into the output directory. A parameter change takes effect on relaunch. Use a fresh output directory for each recording.

Start a headless recording run in one terminal.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=false auto_activate:=false output_dir:="$out"
```

Load the controller inactive in a second terminal and start the recorder. Wait for the recorder to subscribe to both topics.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 run controller_manager spawner cartesian_force_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_force_controller/force_tracking
```

Activate the experiment in a third terminal. After the terminal phase and torque ramp-down, record at least 0.4 s of additional simulation time. Stop the bag recorder, then stop Gazebo to close the CSV. Run the report script against the recording directory.

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 control set_controller_state cartesian_force_controller active
# After termination and ramp-down, before closing Gazebo:
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
# After stopping the recorder and Gazebo:
python3 scripts/gazebo_fr3_hfs_cartesian_force_report.py "$out"
```

[Analysis and plotting script](../../scripts/gazebo_fr3_hfs_cartesian_force_report.py)

For Run 12, add `case:=run12` to the launch command and use the same `out` in all three terminals. The comparison script reads the supplied `force_tracking_run_12_0.mcap` and the simulation CSV generated by the preceding analysis command.

```bash
python3 scripts/gazebo_fr3_hfs_run12_comparison.py "$out" \
  data/force_tracking_run_12_0/force_tracking_run_12_0.mcap
```

## Validation and results

### Run 12 pose and the restored 20 mm workspace limit

The default 2 N case and the 10 N Run 12 case now share the initial joint angles obtained from the hardware bag. The new table height preserves the 0.100 mm sphere clearance confirmed by the native geometry check and both contact logs. The Gazebo table visual and collision footprint grew from 0.50 m × 0.45 m to 0.60 m × 0.55 m, retaining the edge nearest the base. The analytic contact law still uses a horizontal plane at the table height. [Initial state](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) · [Geometry check](../../results/gazebo-fr3-hfs-run12-pose-model-check/model_validation.json)

The active configuration uses the controller's original fixed 20 mm guard. The HFS YAML no longer contains the trial override. [Controller guard](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp#L43) · [HFS parameters](../../src/fr3_hmfc/config/cartesian-force-hfs.yaml)

After rebuilding, the 10 N retest triggered `workspace_limit` at 20.0 mm of X displacement, after 3.83 s on the force plateau. The measured initial sphere clearance was 0.100 mm. [Verification metrics](../../results/gazebo-fr3-hfs-cartesian-force-run12-restored-20mm/run12_comparison.json) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-run12-restored-20mm/bag/metadata.yaml)

### Earlier 60 mm workspace trial

This trial used a temporary 60 mm HFS override. The 10 N run held the reference for 4.85 s. At 5.20 s after activation, joint 4 reached its 0.100 rad excursion limit and stopped the experiment with `joint_limit`. The end effector had moved +32.8 mm in X at termination. The first analytic impact peaked at 16.1 N, and the sphere remained in contact through the upward rebound. [Trial parameters](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/fr3_hfs_controllers.yaml) · [Live parameter query](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/max_tool_travel.txt) · [10 N metrics](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/run12_comparison.json) · [10 N joint and phase metrics](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/validation.json)

The default 2 N retest completed its full hold and planned unload. The analytic reaction stayed within 5.02 mN of 2 N throughout the hold. [2 N hold validation](../../results/gazebo-fr3-hfs-cartesian-force-default-run12-pose/hold_validation.json) · [2 N bag](../../results/gazebo-fr3-hfs-cartesian-force-default-run12-pose/bag/metadata.yaml) · [10 N bag](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/bag/metadata.yaml) · [10 N force and motion plots](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/figures/run12_comparison.pdf) · [10 N joint motion](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/figures/motion.pdf) · [10 N joint effort](../../results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/figures/effort.pdf)

### Run 12 hardware comparison with the 20 mm workspace limit

The initial joint angles are the median of six hardware samples from the last 0.200 s before activation. The table height was calibrated from the sphere geometry at that pose. Both HFS recordings used `HfsHardware`, a 5 kHz controller update rate, 50 µs physics steps and 0.100 mm initial clearance. Stiffness, damping, friction, tool transforms and the HFS guards match the 2 N setup. The programmed reference was 10 N with 0.10 s rise and unload ramps and a 5.80 s plateau. [Initial pose and source checksum](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) · [Comparison script](../../scripts/gazebo_fr3_hfs_run12_comparison.py)

| Metric | FR3 Run 12 force estimate | HFS force estimate | HFS analytic reaction |
| --- | ---: | ---: | ---: |
| Peak during force control | 11.5 N | 9.94 N | 16.1 N |
| Overshoot above the 10 N target | 14.7% | 0% | 61.0% |
| Mean signed error in the common 2 s window | +0.586 N | −0.0817 N | −0.0795 N |
| RMSE in the common 2 s window | 0.595 N | 0.0818 N | 0.0796 N |

The steady comparison window is 1.90–3.90 s after each controller enters `force_control`. Both HFS runs produced the same values to the precision shown. The HFS compression command was at its 10 N ceiling in all plateau telemetry samples. The real and HFS estimates can be compared directly as controller signals. Only HFS provides the independent reaction used to measure the 16.1 N impact.

The simulated sphere first touched at 0.312 s after activation. It compressed the contact by 14.5 µm, then moved upward at up to 3.36 mm/s. At the top of that motion the signed gap was still −1.14 µm. After the initial contact interval the reaction remained positive until the controller stopped, with an interval minimum of 0.557–0.559 N. The sphere rebounded within contact. In the hardware data, the tool point moved upward by about 12.3 µm between two samples as the force estimate rose from 5.35 N to 8.42 N. The roughly 48 Hz force telemetry and 30 Hz joint recording establish no observed loss of contact. Resolving brief hardware separation requires a direct contact measurement at finer time resolution.

Both HFS runs held the 10 N reference for 3.83 s. At 4.18 s after activation the software end effector had moved by +20.0 mm along X and −0.173 mm along Z, crossing the 20 mm Cartesian displacement guard and triggering `workspace_limit` before the scheduled unload. The controller regulates Z force in this case and the simulated contact has zero tangential friction. The hardware reference went through its full plateau and unload ramps, and the controller reached `complete`. [Workspace guard](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp#L423) · [First run metrics](../../results/gazebo-fr3-hfs-cartesian-force-run12/run12_comparison.json) · [Repeat metrics](../../results/gazebo-fr3-hfs-cartesian-force-run12-repeat/run12_comparison.json)

The plots use time since force control began. The X displacement is relative to each run's first controller sample.

![Run 12 force, compression command, and X displacement](../figures/gazebo-fr3-hfs-cartesian-force/run12_comparison.png)

![Run 12 first contact, simulated sphere gap, and vertical velocities](../figures/gazebo-fr3-hfs-cartesian-force/run12_impact.png)

[Comparison PDF](../figures/gazebo-fr3-hfs-cartesian-force/run12_comparison.pdf) · [First contact PDF](../figures/gazebo-fr3-hfs-cartesian-force/run12_impact.pdf) · [Joint motion](../../results/gazebo-fr3-hfs-cartesian-force-run12/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-run12/figures/effort.pdf) · [First ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-run12/bag/metadata.yaml) · [Repeat ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-run12-repeat/bag/metadata.yaml) · [Analytic contact CSV](../../results/gazebo-fr3-hfs-cartesian-force-run12/contact.csv)

### 2 N baseline at 5 kHz with 0.100 mm clearance

The table was raised by another 0.100 mm. The generated model used `HfsHardware` and the same initial pose, controller parameters, contact stiffness and damping as the 0.200 mm trial. The geometry check gave 0.100 mm clearance and the recorded normal reaction was zero throughout taring. [Table configuration](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) · [Geometry check](../../results/gazebo-fr3-hfs-gap-100um-model-check/model_validation.json)

| Metric | 0.100 mm clearance | 0.200 mm baseline |
| --- | ---: | ---: |
| First impact peak | 2.94–2.95 N | 4.83 N |
| Largest reopening after first contact, before unloading | 18.1 µm | 38.8 µm |
| Maximum analytic force error over the full 2 s hold | 3.82 mN | 3.86 mN |

In both completed runs, the hold lasted from 2.25 to 4.25 s after activation. The analytic reaction stayed positive and within 2.0 ± 0.2 N over all 2,001 contact intervals per run. All 99 samples of the controller's force estimate per run were also inside that band. The controller entered the planned unload and reached `complete` at 5.62 s. All seven effort commands reached zero. [First hold validation](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/hold_validation.json) · [Confirmation hold validation](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-confirmation/hold_validation.json) · [First rebound metrics](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/rebound_validation.json) · [Confirmation rebound metrics](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-confirmation/rebound_validation.json) · [0.200 mm rebound metrics](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/rebound_validation.json)

In one repeat, the sphere contacted the table within the first 5.20 ms of simulated time, before controller activation. The analytic reaction reached 75.7 N immediately before activation and the controller entered `force_limit` on its first update, before taring. This startup trial was excluded from the impact and hold comparison. [Startup metrics](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-repeat/startup_validation.json) · [Startup ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-repeat/bag/metadata.yaml)

![HFS force tracking and clearance with a 0.100 mm initial gap](../figures/gazebo-fr3-hfs-cartesian-force/gap-100um-force.png)

[Force and clearance PDF](../figures/gazebo-fr3-hfs-cartesian-force/gap-100um-force.pdf) · [Joint motion](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/figures/effort.pdf) · [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/bag/metadata.yaml) · [Analytic contact](../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/contact.csv)

### Earlier 5 kHz runs with 0.200 mm clearance

The table was raised by 1.85 mm from the earlier large-gap case. The generated controller YAML matched the earlier 5 kHz run, and the contact settings differed only in the plane height. The runs used the original stiffness, damping, zero preload and force guards. The native model check verified the initial clearance and the analytic log recorded zero normal force during taring. [Table configuration](../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) · [Geometry check](../../results/gazebo-fr3-hfs-close-gap-model-check/model_validation.json)

| Measurement | First run | Repeat |
| --- | ---: | ---: |
| Initial sphere clearance | 0.200 mm | 0.200 mm |
| Peak downward approach speed before contact | 2.85 mm/s | 2.85 mm/s |
| Peak analytic reaction during the run | 4.83 N | 4.83 N |
| 2 N hold window after activation | 2.25–4.25 s | 2.25–4.25 s |
| Controller force RMSE over the hold | 2.17 mN | 2.17 mN |
| Analytic force RMSE over the hold | 2.22 mN | 2.22 mN |
| Maximum analytic force error over the hold | 3.85 mN | 3.86 mN |
| Termination | `complete` at 5.62 s | `complete` at 5.62 s |

The two hold boundaries were reconstructed from the known cubic unload reference and the controller elapsed time. Each hold window contains 99 force-feedback samples and 2,001 analytic contact intervals that cover the full 2 s. Both recorded force signals stayed inside 2.0 ± 0.2 N, and the analytic reaction remained positive throughout the window. Both runs entered the planned unload, reached `complete`, and ramped every effort command to zero. The original stiffness passed both runs. [First hold validation](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/hold_validation.json) · [Repeat hold validation](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/hold_validation.json)

After a brief initial rebound, the sphere re-established contact and remained on the table through the hold. The plot shows taring, contact, the full hold and unloading. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/close-gap-force.pdf)

![HFS small-gap force tracking and clearance](../figures/gazebo-fr3-hfs-cartesian-force/close-gap-force.png)

| Run | Recordings | Figures |
| --- | --- | --- |
| First | [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/bag/metadata.yaml) · [Force telemetry](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/force_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/joint_states.csv) · [Analytic contact](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/contact.csv) | [Joint motion](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-close-gap/figures/effort.pdf) |
| Repeat | [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/bag/metadata.yaml) · [Force telemetry](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/force_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/joint_states.csv) · [Analytic contact](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/contact.csv) | [Force and clearance](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/force.pdf) · [Joint motion](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/effort.pdf) |

### Earlier 5 kHz runs with 2.05 mm clearance

Both runs used `HfsHardware`, a 50 µs physics step, and the original 2 N controller profile and tare thresholds. The first run used the original analytic stiffness. A temporary [comparison launch](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/comparison.launch.py) lowered stiffness for the second run. The generated controller YAML was identical in both runs. Contact damping remained at $10^3\,\mathrm{N\,s/m}$. The small-gap configuration retains 5 kHz and the original contact stiffness.

| Measurement | Original stiffness | Reduced stiffness |
| --- | ---: | ---: |
| Analytic stiffness | $10^6$ N/m | $10^5$ N/m |
| Median joint-state timestamp interval | 0.200 ms | 0.200 ms |
| Peak joint-7 speed through taring | $2.37\times10^{-10}$ rad/s | $2.37\times10^{-10}$ rad/s |
| First force-control sample after activation | 0.262 s | 0.262 s |
| First to last nonzero reaction interval | 0.770–0.776 s | 0.770–0.785 s |
| Analytic reaction peak | 25.2 N | 15.5 N |
| Termination and elapsed controller time | `contact_lost`, 0.830 s | `contact_lost`, 0.829 s |
| Time spent at the 2 N reference plateau | 0 s | 0 s |

The 5 kHz runs completed the continuous stationary window. Reducing stiffness decreased the impact peak by 38.6% and extended the initial contact. The sphere separated in both runs, the filtered estimate fell below 0.5 N, and the controller ramped all seven effort commands to zero. The largest sampled reference in each run was 0.404 N. The taring and stop times use the controller's elapsed field. The first run's earliest bag reception stamps lagged that field by up to 183 ms after alignment, so the bag timestamps alone give limited resolution for startup timing. [Original-stiffness validation](../../results/gazebo-fr3-hfs-cartesian-force-5khz/validation.json) · [Reduced-stiffness validation](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/validation.json)

| Run | Recordings | Figures |
| --- | --- | --- |
| Original stiffness | [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-5khz/bag/metadata.yaml) · [Force telemetry](../../results/gazebo-fr3-hfs-cartesian-force-5khz/force_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-force-5khz/joint_states.csv) · [Contact reaction](../../results/gazebo-fr3-hfs-cartesian-force-5khz/contact.csv) | [Force and clearance](../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/force.pdf) · [Motion](../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/effort.pdf) |
| Reduced stiffness | [ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/bag/metadata.yaml) · [Force telemetry](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/force_tracking.csv) · [Joint states](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/joint_states.csv) · [Contact reaction](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/contact.csv) | [Force and clearance](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/force.pdf) · [Motion](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/motion.pdf) · [Joint effort](../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/effort.pdf) |

### Prior 1 kHz baseline

Both runs used the formal HFS launch entry point, loaded `fr3_hmfc/HfsHardware`, and claimed all seven effort interfaces. Both followed `taring → tare_timeout` (phase codes 0 and 14), with zero analytic normal force throughout taring. Times in the new run are relative to controller activation.

| Measurement | Run 1 | Run 2 |
| --- | ---: | ---: |
| Termination time | 2.00 s | 2.00 s |
| Longest sampled stationary span | 14.0 ms | 14.0 ms |
| Peak absolute joint-7 speed before termination | 4.20 rad/s | 3.15 rad/s |
| Peak absolute joint-7 excursion before termination | 2.62° | 1.49° |
| Peak absolute end-effector Z speed in controller telemetry | 3.64 mm/s | 2.79 mm/s |
| Minimum sphere clearance before termination | 2.01 mm | 2.02 mm |
| Peak analytic contact force before termination | 0 N | 0 N |
| Final commands on all seven axes | 0 N·m | 0 N·m |

The controller restarts the stationary window whenever a joint speed exceeds 0.02 rad/s or its position deviates by more than 0.02 rad from the activation pose. Reconstructing the window from the sampled joint states gives 14.0 ms in both runs, below the required 250 ms. Joint 7 dominates these violations. The end-effector Z speed stayed within the separate 20 mm/s guard. The runs stopped before the hold-to-force transition and the 2 N reference. [Tare checks in the controller](../../src/fr3_joint_controller/src/cartesian_force_controller.cpp#L437) · [Run 1 validation](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/validation.json) · [Run 2 validation](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e-repeat/validation.json)

With the previous controller revision `85b3147` and `HfsHardware`, taring did not apply joint PD effort. That run reached the table at 0.518 s after tare, recorded a 25.1 N impact peak, then ended with `contact_lost` at 0.578 s after tare. Both controller revisions stopped before reaching the 2 N hold. [Previous HfsHardware run](../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/validation.json) · [Earlier force-sign check](../../results/gazebo-fr3-hfs-cartesian-force-trial/validation.json) · [Earlier contact-loss threshold trial](../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/validation.json)

[Run 1 ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/bag/metadata.yaml) · [Force telemetry CSV](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/force_tracking.csv) · [Joint-state CSV](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/joint_states.csv) · [Contact CSV](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/contact.csv) · [Launch log](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/launch.log) · [Run 2 ROS bag](../../results/gazebo-fr3-hfs-cartesian-force-ff2153e-repeat/bag/metadata.yaml)

## 1 kHz baseline figures

Joint 7 and the maximum speed of the other six joints during taring, with the 0.02 rad/s stationary threshold. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/tare.pdf)

![Joint speeds during taring](../figures/gazebo-fr3-hfs-cartesian-force/tare.png)

The force estimate during taring, the analytic normal force and the sphere-to-table clearance. The force reference and compression request stay at zero. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/force.pdf)

![Force and sphere clearance](../figures/gazebo-fr3-hfs-cartesian-force/force.png)

Joint displacement relative to the activation pose, joint velocity relative to zero, and the Z speeds of the sphere center and end effector. The 20 mm/s guard applies to the end effector. The plots include the first 0.4 s after timeout, during which joint 7 drifts as the effort commands ramp to zero. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/motion.pdf)

![Joint motion and vertical speed](../figures/gazebo-fr3-hfs-cartesian-force/motion.png)

Seven controller commands before gravity compensation and the corresponding Gazebo joint effort states. [PDF](../figures/gazebo-fr3-hfs-cartesian-force/effort.pdf)

![Controller commands and Gazebo joint efforts](../figures/gazebo-fr3-hfs-cartesian-force/effort.png)
