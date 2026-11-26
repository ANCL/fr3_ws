"""Run the recorded 020 pose or its stationary IAC1E2 regulation experiment."""
import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.gazebo_020 import CONTROLLER_FILE, create_scene
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def setup(context):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    regulation = LaunchConfiguration('regulation').perform(context) == 'true'
    default_output = Path.cwd() / 'results/iac1_tracking_020' / ('regulation' if regulation else 'model')
    output = Path(LaunchConfiguration('output_dir').perform(context) or default_output).resolve()
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    fixture = 'iac1e2_020_regulation.json' if regulation else 'iac1_tracking_020_initial.json'
    params = json.loads((config / fixture).read_text())
    params['friction_mu'] = float(LaunchConfiguration('friction_mu').perform(context))
    params['tangent_disturbance_N'] = float(LaunchConfiguration('tangent_disturbance').perform(context))

    controllers = ['joint_state_broadcaster']
    controller_config = config / CONTROLLER_FILE
    if regulation:
        if any((output / name).exists() for name in ('regulation.csv', 'regulation_complete.txt')):
            raise ValueError(f'{output} already contains a regulation run; specify a fresh output_dir')
        output.mkdir(parents=True, exist_ok=True)
        controller_yaml = yaml.safe_load(controller_config.read_text())
        name = 'iac1e2_regulation'
        controller_yaml['controller_manager']['ros__parameters'][name] = {
            'type': 'fr3_hmfc/Iac1e2RegulationController'}
        controller_yaml[name] = {'ros__parameters': {'output_dir': str(output), **{
            key: params[key] for key in ('preload_N', 'desired_force_N', 'force_gain',
                                         'adaptation_gain', 'duration_s', 'force_ramp_s', 'held_joint')}}}
        controller_config = output / CONTROLLER_FILE
        controller_config.write_text(yaml.safe_dump(controller_yaml))
        controllers.append(name)

    actions, geometry = create_scene(
        output=output, gui=gui, q_initial=params['q_initial_rad'],
        step=LaunchConfiguration('physics_step').perform(context),
        controller_config=controller_config, controllers=controllers,
        analytic_contact=regulation, preload=params.get('preload_N', 0.0),
        friction_mu=params['friction_mu'], tangent_disturbance=params['tangent_disturbance_N'],
    )
    if regulation:
        (output / 'regulation_config.json').write_text(json.dumps({**params, **geometry}, indent=2)+'\n')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('regulation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value='0.00005'),
        DeclareLaunchArgument('friction_mu', default_value='0'),
        DeclareLaunchArgument('tangent_disturbance', default_value='0'),
        DeclareLaunchArgument('output_dir', default_value=''),
        OpaqueFunction(function=setup),
    ])
