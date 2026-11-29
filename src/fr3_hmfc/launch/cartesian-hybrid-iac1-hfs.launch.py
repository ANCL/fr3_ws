"""Run the FR3 adaptive Cartesian hybrid controller in the HFS scene."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

CONTROLLER = 'cartesian_hybrid_iac1_controller'


def _setup(context):
    share = Path(get_package_share_directory('fr3_hmfc'))
    upstream = Path(get_package_share_directory('fr3_contact_controller'))
    upstream_yaml = upstream / f'{CONTROLLER}.yaml'
    parameters = yaml.safe_load(upstream_yaml.read_text())[CONTROLLER]['ros__parameters']
    plugin = parameters.pop('type')
    profile = load_config('cartesian-hybrid-iac1-hfs')
    parameters.update(profile['controller'])
    gamma = LaunchConfiguration('adaptation_gamma').perform(context)
    if gamma:
        parameters['adaptation_gamma'] = float(gamma)

    friction = LaunchConfiguration('case').perform(context) == 'friction'
    wrist = LaunchConfiguration('wrist').perform(context)
    name = 'gazebo-fr3-hfs-cartesian-hybrid-iac1'
    if friction:
        name += '-friction'
    scene = {}
    if wrist != 'hold':
        name += f'-{wrist}'
        parameters.update(profile['aligned_wrist_controller'])
        parameters['vertical_wrist'] = wrist == 'vertical'
        if wrist == 'aligned-hold':
            parameters['align_wrist_until_contact'] = True
        scene['initial_state_file'] = str(
            share / 'config/gazebo-fr3-hfs/fr3_hfs_vertical_initial.json')
    feedback = LaunchConfiguration('force_feedback').perform(context)
    if feedback == 'base-z':
        name += '-base-z'
        parameters['force_feedback_base_z'] = True
    compensation = LaunchConfiguration('friction_compensation').perform(context)
    if compensation != 'false':
        if not (friction and feedback == 'magnitude'):
            raise ValueError('Friction compensation requires case:=friction and X/Z magnitude feedback')
        name += '-compensated'
        if compensation == 'estimated':
            name += '-estimated'
            parameters['friction_compensation_estimated_geometry'] = True
        parameters.update(profile['friction_compensation'])
        parameters['friction_compensation_mu'] = profile['scene']['friction_mu']
        parameters['friction_compensation_stiffness'] = load_config(
            'gazebo-fr3-hfs/fr3_hfs_contact')['scene']['tangent_stiffness']
    output = Path(LaunchConfiguration('output_dir').perform(context)
                  or Path.cwd() / 'results' / name).resolve()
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
            'friction_mu': str(profile['scene']['friction_mu']) if friction else '0',
            'force_error_profile': LaunchConfiguration('force_error_profile'),
            'physics_step': LaunchConfiguration('physics_step'),
            'controller_config': str(config),
            'controllers': controllers,
            **scene,
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('case', default_value='default', choices=['default', 'friction'],
                              description='Select the frictionless or sliding-friction contact case'),
        DeclareLaunchArgument('wrist', default_value='hold',
                              choices=['hold', 'aligned-hold', 'vertical'],
                              description='Hold the original wrist, align until contact, or track base -Z'),
        DeclareLaunchArgument('force_feedback', default_value='magnitude',
                              choices=['magnitude', 'base-z'],
                              description='Use the tared X/Z force magnitude or signed base Z component'),
        DeclareLaunchArgument('friction_compensation', default_value='false',
                              choices=['true', 'false', 'estimated'],
                              description='Use fixed or IAC1E2-estimated geometry for friction compensation'),
        DeclareLaunchArgument('output_dir', default_value='',
                              description='Output directory, defaults to a case-specific results path'),
        DeclareLaunchArgument('auto_activate', default_value='true', choices=['true', 'false'],
                              description='Activate with the broadcaster; disable for bag setup'),
        DeclareLaunchArgument('adaptation_gamma', default_value='',
                              description='Override the controller adaptation gain'),
        DeclareLaunchArgument('force_error_profile', default_value='',
                              description='HFS controller force error profile'),
        DeclareLaunchArgument('physics_step', default_value='0.00005',
                              description='Gazebo physics step in seconds'),
        OpaqueFunction(function=_setup),
    ])
