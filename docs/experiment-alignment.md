# FR3 hybrid experiment alignment proposal

[English](experiment-alignment.md) | [简体中文](zh-cn/experiment-alignment.md)

This proposal extracts the hybrid implementation in `contact-control-franka` and compares it with the [existing spherical-tool FIC1 simulation](sphere-tool.md). The user selected hybrid. Implementation follows approval of the proposed conditions.

## Review decisions

Use **2 N, a positive base-X displacement of 20 cm, a 40 s quintic trajectory, a 1 s endpoint hold and a 2 s unloading ramp**. Match the experimental seven-joint approach pose, reduced control on joints 2/4 and independent PD torque on the other five joints. Retain the reviewed spherical tool and use its center as the simulation TCP. Use a horizontal frictionless plane with a proposed initial sphere clearance of 1 mm, giving a plane height of approximately 0.309 m.

The 2 N and 20 cm values come from experimental README examples. The 1 mm clearance is a proposed design value. Tool geometry, mass and contact compliance come from the validated simulation. Device measurements or exported robot state will supply subsequent installation updates. This first version aligns the control task, state machine, gains and operating bounds in the experimental code.

## Existing and planned run entries

During review, the existing spherical-tool FIC1 entry remains available and keeps Gazebo open after the trajectory:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1_sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui_manual"
```

This command runs the existing FIC1 case. After approval, a separate `hybrid_sphere.launch.py` will provide the same GUI behavior, with dedicated run, verification and plotting scripts. Data will reside in `results/hybrid_spherical_tool/`, with a separate bilingual result report.

## Sources and evidence

| Source | Inspected material |
| --- | --- |
| Experimental commit `a0af59275f459ac5de37ac20ae02e8c43efb2e52` | [Hybrid configuration](../../contact-control-franka/config/cartesian_hybrid_control.conf), [shared program](../../contact-control-franka/src/cartesian_force_program.cpp), [reduced dynamics](../../contact-control-franka/src/planar_dynamics.h), [README](../../contact-control-franka/README.md) |
| Simulation baseline `69826114db30a56318514ea7530cb3a93dded65d` | [Launch/model generation](../src/fr3_hmfc/launch/fic1_seven.launch.py), [seven-axis control law](../src/fr3_hmfc/include/fr3_hmfc/fic1_seven.hpp), [tool Xacro](../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) |
| Static geometry review | [Raw JSON](../results/experiment_alignment_review/hybrid_geometry.json), [calculation script](../results/experiment_alignment_review/inspect_geometry.py) |

The experimental checkout contains no run CSV or exported robot state. Configuration specifies the approach pose and control settings; force and X displacement are command-line arguments. The README offers both `./build/cartesian_hybrid_control 2.0 0.01` and `./build/cartesian_hybrid_control 2.0 0.20`. Source conditions govern the extraction: for example, the X integrator remains enabled from 40 s through the endpoint hold and unloading.

Recompute the static review with:

```bash
source scripts/simulation_env.sh
python3 results/experiment_alignment_review/inspect_geometry.py
```

The script reads the experimental configuration and current tool Xacro, checks inverse kinematics, joint bounds, Jacobians and distal clearance at 201 path points, and updates the JSON beside it. The project keeps `results/` as local evidence.

## Differences from the existing spherical-tool case

| Item | Existing spherical-tool FIC1 | Experimental hybrid / proposed alignment |
| --- | --- | --- |
| Task control | Coupled seven-axis inverse dynamics for sphere X/Z and five held coordinates | Joints 2/4 control X motion and Z force; five independent PD torques |
| Initial state | Sphere X of 0.450 m from inverse kinematics; 100 mm initial reference error | Experimental joint preset; X reference starts at measured initial X |
| Contact startup | 9.98 N preload and 1 s activation blend | Free-space tare, simultaneous force ramp and X motion, contact seeking and confirmation |
| Force target | Constant 10 N feedforward | Proposed 2 N, feedforward plus PI with gains 0.5/0.2 |
| X reference | 0.550–0.750 m over 36 s | Positive 0.20 m displacement from initial X over 40 s |
| X gains | Position/velocity 25/22 | Position/velocity/integral 400/20/5; integral enabled after 40 s |
| Five held joints | Acceleration gains 100/20 within coupled dynamics | Joints 1/3/5/6/7: position 600/600/250/150/50, velocity 50/50/30/25/15 |
| Torque bounds | Joints 1–4: 87 N m; 5–7: 12 N m; rate 1000 N m/s | Command limits 12/12/12/12/5/5/5 N m; rate 100 N m/s |
| Plane | Height 0.200 m | Horizontal; proposed height derived from approach pose and 1 mm gap |
| Completion | Continue endpoint reference after 36 s | Hold for 1 s after 40 s, then unload; force below 0.25 N during unloading is normal completion |
| Y and orientation | Five joint coordinates held; Y and orientation vary with geometry | Record these variations while the five joints use independent PD |

## Proposed robot, tool and environment

Use the full precision of the experimental configuration during implementation. Rounded approach angles below are for reading.

| Joint | Preset angle (rad) | Role |
| --- | ---: | --- |
| 1 | −0.00868 | PD hold |
| 2 | 0.0122 | Active |
| 3 | 0.0219 | PD hold |
| 4 | −2.12 | Active |
| 5 | −0.0368 | PD hold |
| 6 | 2.18 | PD hold |
| 7 | 0.844 | PD hold |

The experimental program uses the robot's existing `O_T_EE`, `F_T_EE` and payload fields. The shared contact program contains no `setEE`, `setK` or `setLoad` calls. TCP and payload therefore enter through device configuration. The preset determines geometry for a specified tool; surface placement also requires an initial clearance.

| Item | Proposed setting and basis |
| --- | --- |
| Tool | Existing 20 mm sphere radius, 80 mm flange-to-center offset and 0.150 kg mass; consistent center TCP and payload model |
| Approach sphere center | Base-frame $[0.552,0.00353,0.330]^T$ m, calculated using this tool and the experimental preset |
| Approach flange | $[0.548,0.00587,0.410]^T$ m |
| Tool axis | Flange local +Z is approximately $[0.0489,-0.0292,-0.998]^T$ in base axes, nearly downward |
| Plane normal | $[0,0,1]^T$, matching the base-Z force-control task |
| Initial clearance | Proposed 1 mm, within the experimental 10 mm contact-seeking bound |
| Plane height | $z_s=p_{b,z}(q_0)-r-0.001$, approximately 0.309 m; calculated at full precision on launch |
| Surface extent | Retain the 0.7 m × 0.45 m visual surface, centered on the proposed path midpoint |
| Contact | Existing frictionless unilateral spring/damper; stiffness $10^6$ N/m and damping $10^3$ N s/m |
| Timing | Main physics step 50 μs, verification 25 μs; 1 ms control, with physical timestamps and compute duration logged |

Tool and surface measurements are pending. These choices specify the first simulation's physical object. Real `F_T_EE`, `EE_T_K`, payload fields and measured surface geometry will support installation alignment.

## Contact sequence and control interfaces

Start with the robot already at the experimental `t` pose. Reproduce stationary free-space force/torque tare → simultaneous X quintic and 2 s force ramp → contact confirmation after reaction stays at or above 0.5 N for 30 ms → 40 s motion and 1 s endpoint hold → unloading toward the initial force reference. Contact seeking has a 4 s or 10 mm bound. After confirmation, reaction below 0.25 N before unloading is a fault; during unloading it is normal completion. The initial `t` move and manual `h` return are outside the recorded trial.

Preserve the experimental control law. Let $J_a$ contain the sphere X/Z Jacobian columns for joints 2/4, $M_a$ be the corresponding mass block and $c_a$ the selected Coriolis components:

$$
\Lambda=J_a^{-T}M_aJ_a^{-1},\qquad
\mu=J_a^{-T}c_a-\Lambda\dot J_{xz}\dot q.
$$

$$
F_x=\Lambda_{xx}a_x^*+\mu_x,\qquad
F_z=-\operatorname{clip}\!\left(f_r+0.5(f_r-f_m)+I_f,0,10\right),\qquad
\tau_{2,4}=J_a^T[F_x,F_z]^T.
$$

$a_x^*$ uses quintic acceleration feedforward and 400/20 feedback, with integral gain 5 from 40 s onward. Acceleration is bounded at 8 m/s² and the integral contribution at 0.025 m/s². Force integral gain is 0.2 with a 2 N contribution bound; updates follow the source contact, saturation and torque-limit conditions. The Jacobian derivative retains its 10 ms filter and uses all seven measured velocities. The other joints receive independent PD torques.

Reuse seven effort interfaces and synchronous `fr3/robot_time`, `fr3/robot_model` and `fr3/robot_state`. The Gazebo backend supplies loaded gravity once. The contact plugin logs applied force; feedback uses the tared estimate. The experimental program reverses raw Franka wrench signs, while the local adapter already supplies positive environment-on-robot reaction. The simulation controller will use that normalized sign and subtract its tare. Retain the current 5 Hz external-torque estimator and separately log physical force.

The experiment also enables libfranka rate processing through `robot.control(..., true)` and uses default command filtering. The experimental README records build version 0.18.2; current simulation documentation records 0.20.5. Implementation will check versions and processing order, reuse available library functions, and record both the user-limited request and delivered torque. The run manifest will identify the version and extra processing settings. Ideal joints represent compensated internal friction in the current plant.

## Minimal change scope

| File or location | Planned work |
| --- | --- |
| New hybrid controller, plugin declaration and CMake under `src/fr3_hmfc/` | Reduced control, independent PD, contact/unload state machine, guards, tare and logging; reuse the state snapshot |
| New `config/hybrid_parameters.*` and `launch/hybrid_sphere.launch.py` | Freeze source settings and proposed values, use experimental pose and sphere, add an independent entry |
| Existing seven-axis contact plugin | Parameterize its fixed plane height with the current 0.200 m default; synchronize physics, logs and visual surface |
| Launch generation and backend | Reuse tool payload, gravity, time and wrench interfaces with zero initial preload; add command processing and final hold where needed |
| `scripts/` | Hybrid run, verification and LaTeX plots; reuse process isolation, clearance checks and figure style |
| `results/hybrid_spherical_tool/` | CSV, generated models/configuration, version hashes and main/half-step reports |
| `docs/`, `docs/zh-cn/` and both READMEs | Results, run instructions, language switches, source-data and script references |

The case uses an independent controller and preserves the existing spherical-tool FIC1 settings. After completion, it holds the final joint positions and leaves the GUI open. Implementation stays in the project package; the experimental repository, hmfc and upstream sources remain read-only.

## Completed static checks

Each candidate path uses 201 points with the five held angles fixed and the sphere at the tangent-plane contact height. This checks kinematic reachability and sampled geometry; dynamics will be evaluated after approval.

| Metric | 1 cm path | 20 cm path |
| --- | ---: | ---: |
| Endpoint X (m) | 0.562 | 0.752 |
| Maximum joint-2 excursion (rad) | 0.0285 | 0.543 |
| Maximum joint-4 excursion (rad) | 0.0318 | 0.724 |
| Minimum X/Z Jacobian singular value (m/rad) | 0.231 | 0.185 |
| Peak X reference speed (mm/s) | 0.469 | 9.38 |
| Minimum flange clearance (mm) | 99.9 | 97.9 |
| Minimum stem clearance (mm) | 29.5 | 27.9 |
| Minimum link4–7 mesh clearance (mm) | 100 | 93.1 |

Both paths satisfy the experimental active-joint position bounds, 0.80 rad excursion and 0.05 m/rad Jacobian threshold. Y spans approximately 3.53–4.35 mm on the 20 cm path, consistent with its geometric variation in this task. The JSON retains full calculation precision.

## Verification and deliverables after approval

1. Build the plugin. Check the experimental control formulas at fixed states, filtered derivative, limits, integral anti-windup and contact/unload termination. Regress the existing sphere defaults.
2. Use the 1 cm case to check startup and seeking, then run the 2 N, 20 cm main case and half-physics-step verification. Retain experimental gains, references and guards.
3. Enforce source operating bounds: 15 mm X error, 20 mm/s X speed, 30 mm/s Z speed, 20 mm Z travel, 12 N feedback force, 0.80/0.08 rad active/held excursion, and configured joint, Jacobian and command-torque limits.
4. Additional quality targets: in the 40.5–41 s endpoint window, X error below 1 mm and force error below 0.1 N; over 5–41 s, main/half-step maximum sphere-position difference below 0.1 mm and estimated-force difference below 0.1 N. Report contact establishment time, full-run force peaks, limiting counts and unloading termination time.
5. Check sphere contact, flange/stem/wrist clearance and finite surface coverage throughout the run. Dynamic clearance checks include physics-step extrema and bounds on motion between samples. Save raw data, configuration and provenance hashes.
6. Plot position, velocity, contact force, Cartesian control inputs, seven-axis torque/velocity/position and clearance. Label Z as the force-controlled direction. Hybrid uses fixed gains; also log its PI integrals. Use LaTeX text, IEEE TCST figure dimensions and vector PDFs.

The present deliverables are source extraction, geometry checks and the proposal. Simulation results follow implementation. The Chinese [plan](handoff/1123-1-fr3-experiment-alignment/PLAN.md) and [progress](handoff/1123-1-fr3-experiment-alignment/PROGRESS.md) provide the review and recovery entry.
