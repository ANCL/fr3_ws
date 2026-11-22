# FR3 fixed spherical contact tool: model preview

[English](sphere-tool.md) | [简体中文](zh-cn/sphere-tool.md)

This tool prepares the seven-axis [FIC1 offline-hardware experiment](fic1-offline-hardware.md) for sphere–plane contact. The current review stage provides the rigid tool model and a static Gazebo preview. The contact experiment follows the user's geometry review. Positions use the robot base frame; the mounting direction is flange-local $+Z$.

## Quick start

The package is built in this workspace. Open a preview in a separate ROS/Gazebo partition:

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
export ROS_DOMAIN_ID=86 GZ_PARTITION=fr3_sphere_preview
ros2 launch fr3_hmfc sphere_preview.launch.py gui:=true output_dir:="$PWD/results/sphere_preview_manual"
```

Gazebo displays the official FR3, a silver mounting stem and a copper-colored sphere attached to the flange. Use the mouse to orbit and zoom toward the tool. The window stays open until `Ctrl+C` in the launching terminal. Stop an earlier preview in the same partition before starting another. Output files are saved under the selected directory.

## Running the preview

The preview uses the installed ROS 2 Jazzy / Gazebo Harmonic stack and the existing seven-axis FIC1 initial joint configuration. Seven joint angles are baked into fixed transforms in a separate preview URDF. The reusable robot URDF retains all seven revolute joints. This static geometry inspection runs without a controller; the GUI grid is a visual reference.

Use `gui:=false` for a headless import check. The preview writes `sphere_robot.urdf` (movable model), `sphere_preview.urdf` (frozen model) and `sphere_preview.sdf` (world). The robot-state publisher provides the frozen transform tree on `/tf_static`.

## Robot and tool model

| Item | Implementation |
| --- | --- |
| Robot | Official FR3 description, without a gripper |
| Attachment | Fixed `fr3_link8` → `fr3_tool_stem` → `fr3_tool_ball` chain |
| Sphere | Radius 20 mm; center 80 mm along flange-local $+Z$ |
| Stem | Radius 8 mm; length 70 mm; 10 mm overlap with the sphere |
| Tool reach | 100 mm from flange to the furthest sphere surface |
| Mass | Sphere 0.100 kg; stem 0.050 kg; total 0.150 kg |
| Inertia | Uniform solid sphere and cylinder, each about its center of mass |
| Geometry | Matching visual and collision primitives; rigid fixed joints |
| Initial wrist clearance | 11.4 mm above the sphere's horizontal tangent plane, evaluated using the official link7 collision mesh |

Dimensions and masses are simulation design values. The model is a project-owned [Xacro wrapper](../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) around the installed official robot. Gazebo loads its URDF through the standard [URDF-to-SDF import path](https://gazebosim.org/docs/harmonic/spawn_urdf/). Conversion retains the tool primitives and combines their inertial contribution with the distal moving link.

## Contact and controller integration

The next stage uses the sphere center as the TCP. For a horizontal plane with upward unit normal $n$, the sphere's contact point is $p_c=p_b-rn$, where $p_b$ is the ball center and $r$ its radius. The normal force acts through the ball center. TCP kinematics, Jacobians, tool load and initial preload will be updated together in a separate seven-axis FIC1 case. The existing experiment supplies the controller architecture, physical-time adapter and unilateral frictionless spring–damper contact mechanism.

The completed trajectory will be evaluated for tracking, contact force, tool and wrist clearance, joint limits and timing. This task evaluates the new tool case independently.

## Configuration and build

| Source | Purpose |
| --- | --- |
| [fr3_sphere.urdf.xacro](../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | Tool dimensions, masses, inertia, visual and collision primitives |
| [sphere_preview.launch.py](../src/fr3_hmfc/launch/sphere_preview.launch.py) | Static posture, camera, Gazebo world, robot insertion and transforms |
| [fic1_parameters.json](../src/fr3_hmfc/config/fic1_parameters.json) | Existing initial joint configuration |
| [sphere_tool_check.py](../scripts/sphere_tool_check.py) | Geometry, inertia, pose, wrist clearance and SDF import checks |

After initializing the workspace with the full build script, rebuild the project package with:

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

The existing [full build script](../scripts/build.sh) initializes all selected workspace packages. Xacro and launch changes take effect on the next launch when using the symlink installation.

## Validation

The package build passed. `check_urdf`, Python compilation, headless import and graphical Gazebo insertion passed. The [verification script](../scripts/sphere_tool_check.py) checked seven movable joints, fixed tool mounting, analytic inertias, matching primitive geometry, preservation of every link pose in the static model, initial distal mesh clearance and tool mass after SDF reduction. The live Gazebo scene contained both tool visuals with the expected sphere radius.

```bash
source scripts/simulation_env.sh
python3 scripts/sphere_tool_check.py --preview results/sphere_preview_manual
```

The script saves `sphere_validation.json` and converted SDFs beside the generated URDFs. The executed check used [results/sphere_preview_review](../results/sphere_preview_review/); its scene response is `scene.pbtxt`. These local output files follow the workspace's ignored-results convention. Full contact-control validation is the next stage after geometry approval.

## Model preview

![Gazebo FR3 with the fixed spherical tool](figures/sphere_tool/gazebo_preview.png)

This is the actual Gazebo preview of the official robot and attached tool. The [Chinese task handoff](handoff/1121-4-fr3-spherical-tool/PROGRESS.md) records the implementation and the review checkpoint.
