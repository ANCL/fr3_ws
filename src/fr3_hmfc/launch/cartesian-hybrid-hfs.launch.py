"""Run the FR3 Cartesian hybrid controller in the HFS scene."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

CONTROLLER = 'cartesian_hybrid_controller'


def _setup(context):
    share = Path(get_package_share_directory('fr3_hmfc'))
    upstream = Path(get_package_share_directory('fr3_contact_controller'))
    parameter_file = upstream / f'{CONTROLLER}.yaml'
    parameters = yaml.safe_load(parameter_file.read_text())[CONTROLLER]['ros__parameters']
    plugin = parameters.pop('type')
    parameters.update(load_config('cartesian-hybrid-hfs')['controller'])
    case = LaunchConfiguration('case').perform(context)
    name = 'gazebo-fr3-hfs-cartesian-hybrid'
    scene = {}
    if case == 'run04':
        name += '-run04'
        parameters.update(load_config('cartesian-hybrid-hfs-run04')['controller'])
        scene['initial_state_file'] = str(
            share / 'config/gazebo-fr3-hfs/fr3_hfs_hybrid_run04_initial.json')

    output = Path(LaunchConfiguration('output_dir').perform(context) or Path.cwd() / 'results' / name).resolve()
    output.mkdir(parents=True, exist_ok=True)
    config = output / 'fr3_hfs_controllers.yaml'
    write_controller_config(config, CONTROLLER, plugin, parameters,
                            base=share / 'config/gazebo-fr3-hfs/fr3_hfs_controllers.yaml')
    controllers = 'joint_state_broadcaster'
    if LaunchConfiguration('auto_activate').perform(context) == 'true':
        controllers += f' {CONTROLLER}'
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/gazebo-fr3-hfs.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'output_dir': str(output),
            'contact_backend': 'analytic',
            'friction_mu': LaunchConfiguration('friction_mu'),
            'controller_config': str(config),
            'controllers': controllers,
            **scene,
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('case', default_value='default', choices=['default', 'run04']),
        DeclareLaunchArgument('friction_mu', default_value='0',
                              description='Analytic ball-on-table friction coefficient'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='Output directory, defaults to a case-specific results path'),
        DeclareLaunchArgument('auto_activate', default_value='true', choices=['true', 'false'],
                              description='Activate with the broadcaster; disable for bag setup'),
        OpaqueFunction(function=_setup),
    ])
