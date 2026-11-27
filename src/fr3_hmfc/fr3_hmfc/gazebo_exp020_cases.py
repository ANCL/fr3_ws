"""Run the recorded exp020 pose or its stationary IAC1E2 regulation experiment."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
from fr3_hmfc.gazebo_exp020 import EXP020
from fr3_hmfc.gazebo_scene import create_scene
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def setup(context, profile):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    regulation = LaunchConfiguration('regulation').perform(context) == 'true'
    default_output = (profile['launch']['output_dir'] if regulation else
                      'results/iac1_tracking_exp020/model')
    output = Path(LaunchConfiguration('output_dir').perform(context) or default_output).resolve()
    gui = LaunchConfiguration('gui').perform(context) == 'true'
    params = (profile['scene'] | profile['controller'] if regulation else
              json.loads((config / 'iac1_tracking_exp020_initial.json').read_text()))
    for argument, key in (('friction_mu', 'friction_mu'), ('tangent_disturbance', 'tangent_disturbance_N')):
        override = LaunchConfiguration(argument).perform(context)
        params[key] = float(override) if override else params.get(key, 0.0)
    step = LaunchConfiguration('physics_step').perform(context)
    if not step:
        step = str(profile['scene']['physics_step']) if regulation else '0.00005'

    controllers = ['joint_state_broadcaster']
    controller_file = f'{EXP020.world}_controllers.yaml'
    controller_config = config / controller_file
    if regulation:
        if any((output / name).exists() for name in ('regulation.csv', 'regulation_complete.txt')):
            raise ValueError(f'{output} already contains a regulation run; specify a fresh output_dir')
        output.mkdir(parents=True, exist_ok=True)
        name = 'iac1e2_regulation'
        write_controller_config(output / controller_file, name, 'fr3_hmfc/Iac1e2RegulationController',
                                profile['controller'] | {'output_dir': str(output)}, base=controller_config)
        controller_config = output / controller_file
        controllers.append(name)

    actions, geometry = create_scene(
        scene=EXP020, config=config,
        output=output, gui=gui, q_initial=params['q_initial_rad'],
        step=step,
        controller_config=controller_config, controllers=controllers,
        analytic_contact=regulation, preload=params.get('preload_N', 0.0),
        friction_mu=params['friction_mu'], tangent_disturbance=params['tangent_disturbance_N'],
        contact_parameters={key: profile['scene'][key] for key in ('stiffness', 'damping', 'tangent_stiffness')},
    )
    if regulation:
        params['physics_step'] = float(step)
        (output / 'regulation_config.json').write_text(json.dumps({**params, **geometry}, indent=2)+'\n')
    return actions


def launch_description(regulation_default):
    profile = load_config(EXP020.contact_config)
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value=str(profile['launch']['gui']).lower(), choices=['true', 'false']),
        DeclareLaunchArgument('regulation', default_value=str(regulation_default).lower(), choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value='', description='Override the case physics step in seconds'),
        DeclareLaunchArgument('friction_mu', default_value='', description='Override the regulation friction coefficient'),
        DeclareLaunchArgument('tangent_disturbance', default_value='', description='Override the disturbance in N'),
        DeclareLaunchArgument('output_dir', default_value=''),
        OpaqueFunction(function=setup, kwargs={'profile': profile}),
    ])
