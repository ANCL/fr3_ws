# Control and dynamics interfaces

[中文](zh-cn/INTERFACES.md) · [Baseline](../README.md)

This report applies to the pinned single-arm effort-mode Gazebo backend. Stages C and D passed; runtime evidence is summarized in the baseline README. It does not certify hardware equivalence.

| Quantity | Access | Unit / frame | Physical meaning and limit |
|---|---|---|---|
| Joint position $q$, velocity $\dot q$ | `fr3_joint1` … `fr3_joint7` `/position`, `/velocity`; `/joint_states` | rad, rad/s; URDF joint axes | Gazebo joint configuration and velocity |
| Joint effort | Seven `/effort` state interfaces; `/joint_states.effort` | N m; URDF joint axes | Gazebo transmitted joint wrench projected on the axis; not a copy of commanded torque |
| Effort command | Seven `/effort` command interfaces | N m; URDF joint axes | Controller torque excluding gravity compensation |
| Franka state | `FrankaRobotState` semantic component on `fr3/robot_state`; official state broadcaster | Mixed SI; frames in message headers | Synthetic `franka::RobotState`, not a complete FCI/network emulator |
| Model | `FrankaRobotModel` semantic component on `fr3/robot_model` and `fr3/robot_state` | See rows below | Offline libfranka model from bare-arm description URDF |
| End-effector pose | `getPoseMatrix(kEndEffector)`; 16 `0` … `15` `/cartesian_pose_state`; state `O_T_EE` | Translation m; orientation dimensionless; base O | Column-major homogeneous matrix. Tool and stiffness transforms are identity in this backend |
| End-effector velocity | $V_O=J_O\dot q$; synthetic `O_dP_EE_d` and `O_dP_EE_c` | m/s, rad/s; base O | Those desired/commanded fields mirror the measured model velocity in simulation |
| Jacobian | `getZeroJacobian(kEndEffector)` / `getBodyJacobian(...)` | Linear block m/rad; angular block dimensionless | $6\times7$, column-major; zero Jacobian expressed in base O, body Jacobian in requested body frame |
| Inertia | `getMassMatrix()` | kg m²; joint space | $7\times7$, column-major, model quantity |
| Gravity and Coriolis | `getGravityForceVector()`, `getCoriolisForceVector()` | N m; joint space | $g(q)$ and $c(q,\dot q)=C(q,\dot q)\dot q$, not the full Coriolis matrix |
| Estimated external wrench | State `O_F_ext_hat_K`, `K_F_ext_hat_K`; six `fr3_tcp/force.*`, `torque.*` states | N, N m; O or K as named | Estimated torque residual, not Gazebo contact-force truth. TCP scalar interfaces use K |

## Torque and gravity
World gravity stays enabled. The Gazebo decorator computes gravity from the simulation URDF with Pinocchio and adds it after the wrapped effort write:

$$\tau_{\mathrm{Gazebo}}=\tau_{\mathrm{controller}}+g_{\mathrm{simulation}}(q).$$

The official impedance example commands only stiffness and damping torque. Adding gravity again in a future controller would double-compensate it. The Franka model used for dynamics is generated separately from the bare-arm description; tool/load configuration and inertial agreement must be checked before future experiments.

The synthetic Franka `tau_J` is set to $g(q)+c(q,\dot q)$, without measured acceleration or contact. It is therefore different from the Gazebo transmitted-effort state. `tau_J_d` stays zero rather than reflecting the active impedance command. Desired joint/Cartesian states mirror the measured states. Error/contact flags, loads and communication success are defaults, not evidence of physical sensing or FCI health.

## External wrench and reference point
The backend filters a residual based on transmitted effort, model gravity, Coriolis and finite-difference acceleration, with a 5 Hz low-pass, then solves the Jacobian-transpose least-squares problem. Its wrench is referenced to the model end-effector/stiffness point. With identity tool transforms, EE, flange and K coincide; the base and EE orientations generally differ. Conversion from O to K rotates both force and moment separately. A different reference point would also require a moment shift, which this identity-tool simulation does not validate.

A known-force test established this pinned baseline backend's reaction convention: world +Z 30 N produced median O-frame Z = −30.0 N. O is `fr3_link0`, K is `fr3_link8`; force/moment rotation and unloaded TF/model pose were numerically checked. The applied force was cleared. The current real backend exports six TCP scalar states according to its URDF sensor declarations; both baseline values use K. The [seven-axis FIC1 adapter](fic1-offline-hardware.md) normalizes Gazebo's estimated wrench to the environment-on-robot sign and keeps the real backend's official model/state ABI. Device experiments will validate physical sensor calibration and filtering.

## Timing and migration limits
The official world has a 1 ms physics step and the configuration requests 1000 Hz controller updates, measured against simulation time. The impedance run delivered a median 1 ms joint timestamp interval with repeated stamps and up to 19 ms gaps; measured simulation/wall speed was about 0.842. Wall-clock speed, delivered ROS topic rate and hard real-time performance are separate quantities. `/clock`, joint-state timestamps and the 1000 Hz controller-manager parameter were recorded in live validation.

Use the semantic components for model/state access; do not reinterpret interface doubles in project controllers. Successful Gazebo activation does not establish real robot compatibility, collision protection, torque limits, network deadlines, real-time memory behavior or controller safety. No real robot is contacted by this deployment.

## Owning sources
- `src/franka_ros2/franka_gazebo/franka_gazebo_hardware/src/franka_gazebo_hardware_interface.cpp`: state synthesis, residual, state exports and gravity write.
- `src/gz_ros2_control/gz_ros2_control/src/gz_system.cpp`: Gazebo transmitted-effort projection.
- `src/franka_ros2/franka_semantic_components/include/franka_semantic_components/franka_robot_model.hpp`: model API and units.
- `src/franka_ros2/franka_example_controllers/src/fr3/model_example_controller.cpp`: official semantic-component model access example.
- `src/franka_ros2/franka_gazebo/franka_gazebo_bringup/config/franka_gazebo_controllers.yaml`: update rate and official controller gains.
