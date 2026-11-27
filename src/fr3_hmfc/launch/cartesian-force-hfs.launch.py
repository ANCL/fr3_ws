"""Run the FR3 Cartesian force controller in the HFS scene."""

import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _setup(context):
    share = Path(get_package_share_directory('fr3_hmfc'))
    hfs = share / 'config' / 'gazebo-fr3-hfs'
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    initial_state = hfs / 'fr3_hfs_initial.json'
    parameters = load_config('cartesian-force-hfs')['controller']
    parameters['contact_pose'] = json.loads(initial_state.read_text())['q_initial_rad']
    config = output / 'fr3_hfs_controllers.yaml'
    write_controller_config(
        config, 'cartesian_force_controller', 'fr3_joint_controller/CartesianForceController',
        parameters, base=hfs / 'fr3_hfs_controllers.yaml')
    controllers = 'joint_state_broadcaster'
    if LaunchConfiguration('auto_activate').perform(context) == 'true':
        controllers += ' cartesian_force_controller'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'gazebo-fr3-hfs.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'output_dir': str(output),
            'initial_state_file': str(initial_state),
            'contact_backend': 'analytic',
            'controller_config': str(config),
            'controllers': controllers,
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=str(
            Path.cwd() / 'results' / 'gazebo-fr3-hfs-cartesian-force')),
        DeclareLaunchArgument('auto_activate', default_value='true', choices=['true', 'false'],
                              description='Activate with the broadcaster; disable for bag setup'),
        OpaqueFunction(function=_setup),
    ])
