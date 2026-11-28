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
    case = LaunchConfiguration('case').perform(context)
    wrist = LaunchConfiguration('wrist').perform(context)
    output_dir = LaunchConfiguration('output_dir').perform(context)
    output_name = 'gazebo-fr3-hfs-cartesian-force'
    if case == 'run12':
        output_name += '-run12'
    if wrist != 'hold':
        output_name += f'-{wrist}'
    output = Path(output_dir or Path.cwd() / 'results' / output_name).resolve()
    output.mkdir(parents=True, exist_ok=True)
    initial_state = hfs / ('fr3_hfs_initial.json' if wrist == 'hold'
                           else 'fr3_hfs_vertical_initial.json')
    parameters = load_config('cartesian-force-hfs')['controller']
    if case == 'run12':
        parameters.update(load_config('cartesian-force-hfs-run12')['controller'])
    initial = json.loads(initial_state.read_text())
    parameters['contact_pose'] = initial['q_initial_rad']
    config = output / 'fr3_hfs_controllers.yaml'
    plugin = 'CartesianForceVerticalController' if wrist == 'vertical' else 'CartesianForceController'
    write_controller_config(
        config, 'cartesian_force_controller', f'fr3_contact_controller/{plugin}',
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
            'force_error_profile': LaunchConfiguration('force_error_profile'),
            'physics_step': LaunchConfiguration('physics_step'),
            'controller_config': str(config),
            'controllers': controllers,
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('case', default_value='default', choices=['default', 'run12']),
        DeclareLaunchArgument('wrist', default_value='hold',
                              choices=['hold', 'aligned-hold', 'vertical'],
                              description='Use the original wrist, aligned wrist hold, or vertical tracking'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='Output directory, defaults to a case-specific results path'),
        DeclareLaunchArgument('auto_activate', default_value='true', choices=['true', 'false'],
                              description='Activate with the broadcaster; disable for bag setup'),
        DeclareLaunchArgument('force_error_profile', default_value='',
                              description='HFS controller force error profile'),
        DeclareLaunchArgument('physics_step', default_value='0.00005',
                              description='Gazebo physics step in seconds'),
        OpaqueFunction(function=_setup),
    ])
