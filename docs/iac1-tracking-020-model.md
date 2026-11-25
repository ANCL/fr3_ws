# Gazebo model for FR3 IAC1 tracking run 020

[English](iac1-tracking-020-model.md) | [简体中文](zh-cn/iac1-tracking-020-model.md)

This scene recreates the seven-axis FR3, gripped tool, and contact table at the first sample of hardware log `020.csv`. It supports inspection of the initial geometry and ROS 2 interfaces. See the [experiment alignment plan](experiment-alignment.md) for the full experiment.

## Quick start

Run from the root of the built workspace. Gazebo stays open with the arm in the recorded initial pose. Close the window or press Ctrl+C to exit.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1_tracking_020.launch.py gui:=true output_dir:="$PWD/results/iac1_tracking_020/model"
```

Set `gui:=false` for headless operation. The launch still writes the expanded URDF, world, and controller configuration. For an isolated worktree build, load the existing workspace dependencies and build this package:

```bash
source /home/zichen24/Workspace/fr3_ws/scripts/simulation_env.sh
colcon build --base-paths src/fr3_hmfc --packages-select fr3_hmfc --symlink-install
source install/local_setup.bash
```

## Model and signals

| Item | Implementation |
| --- | --- |
| FR3 | Seven revolute joints from the official description, with the base fixed at the world origin. The joint positions come from the first sample of `020.csv`. |
| Tool assembly | Flange adapter, gripper housing, two fixed fingers, tool stem, and a blue sphere. The stop is about **63 mm** from the flange. The sphere diameter is **15 mm** and its center is **235.5 mm** along flange +Z. |
| Software EE | `fr3_020_software_ee` lies **103.4 mm** along flange +Z. `fr3_020_sphere_center` identifies the separate sphere center. Both frames are available through TF. |
| Table | Horizontal at world Z **165 mm**, with a **0.50 m** by **0.45 m** modeled footprint. The sphere, tool, and table have Gazebo collision geometry. |
| Modeling assumptions | The gripped assembly is rigid. The gripper and stem envelopes and inertias are approximate, with a provisional total payload of **0.806 kg**. Gazebo provides collision contact and the table's friction fields are set to zero. |
| Simulation and ROS | The Gazebo physics step is **50 μs**, with a **1 ms** controller-manager update period. Standard `gz_ros2_control` holds the arm with idle effort interfaces, and the joint-state broadcaster publishes `/joint_states`. This scene checks the model and pose hold. The IAC1 tracking contact experiment is a later stage. |

[Tool Xacro](../src/fr3_hmfc/config/fr3_iac1_tracking_020.urdf.xacro) · [Initial joint positions and source hash](../src/fr3_hmfc/config/iac1_tracking_020_initial.json) · [Table and scene](../src/fr3_hmfc/config/iac1_tracking_020.world.sdf) · [Launch file](../src/fr3_hmfc/launch/iac1_tracking_020.launch.py)

## Validation

Run the model check against the generated URDF and world:

```bash
python3 scripts/iac1_tracking_020_model_check.py results/iac1_tracking_020/model
```

The static check confirmed the SDF conversion preserves seven revolute joints and a **15 mm** diameter sphere collision shape. The sphere starts about **175 mm** above the base datum, with **2.14 mm** of clearance from its lowest point to the table. The stem clearance is **9.19 mm**. Software EE X/Z is about **0.553/0.307 m**, matching the first hardware sample. The checker saves the converted SDF and `model_validation.json` in the run directory.

Both GUI and headless Gazebo runs verified `/joint_states` and both tool TF frames. Over 2 s of simulation time, the maximum joint position difference from the first 020 sample was $5.89\times10^{-8}$ rad. The largest TF position-component difference from the static check was $2.42\times10^{-8}$ m. All seven effort command interfaces were available.
