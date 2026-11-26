# FIC1 offline hardware configuration

[English](fic1-offline-hardware.md) | [简体中文](zh-cn/fic1-offline-hardware.md)

From the built workspace root, generate the FR3 descriptions and ros2_control parameters for offline inspection.

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic1-hardware.launch.py output_dir:="$PWD/results/fic1_hardware_config"
```

The launch defaults to `connect:=false` and writes `fic1_robot.urdf`, `fic1_model.urdf` and `fic1_controllers.yaml`. It selects the official `FrankaHardwareInterface` and the same `Fic1Controller` plugin used in Gazebo. Its interface contract includes joint position, velocity and effort, the robot time and model/state snapshot, and gravity-free effort commands. A device experiment uses calibrated TCP and load data, measured preload, and a verified task reference. [Hardware configuration](../src/fr3_hmfc/config/cartesian-fic1-hardware.yaml) · [Controller defaults](../src/fr3_hmfc/config/cartesian-fic1-contact.yaml)

The workspace uses spherical tools for current Gazebo experiments. The earlier flange-contact campaign and interface checks are available in the [archived FIC1 report](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/docs/fic1-offline-hardware.md). [Current FIC1 simulation](reports/sphere-tool.md) · [Controller development](controllers.md)
