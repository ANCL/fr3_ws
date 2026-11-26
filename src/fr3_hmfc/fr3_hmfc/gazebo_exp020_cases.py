"""Launch the exp020 scene, stationary force regulation, or shared tracking."""
import hashlib
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
from fr3_hmfc.gazebo_exp020 import CONTROLLER_FILE, create_scene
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
    controller_config = config / CONTROLLER_FILE
    if regulation:
        if any((output / name).exists() for name in ('regulation.csv', 'regulation_complete.txt')):
            raise ValueError(f'{output} already contains a regulation run; specify a fresh output_dir')
        output.mkdir(parents=True, exist_ok=True)
        name = 'iac1e2_regulation'
        write_controller_config(output / CONTROLLER_FILE, name, 'fr3_hmfc/Iac1e2RegulationController',
                                profile['controller'] | {'output_dir': str(output)}, base=controller_config)
        controller_config = output / CONTROLLER_FILE
        controllers.append(name)

    actions, geometry = create_scene(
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
    profile = load_config('cartesian-iac1e2-exp020-regulation')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value=str(profile['launch']['gui']).lower(), choices=['true', 'false']),
        DeclareLaunchArgument('regulation', default_value=str(regulation_default).lower(), choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value='', description='Override the case physics step in seconds'),
        DeclareLaunchArgument('friction_mu', default_value='', description='Override the regulation friction coefficient'),
        DeclareLaunchArgument('tangent_disturbance', default_value='', description='Override the disturbance in N'),
        DeclareLaunchArgument('output_dir', default_value=''),
        OpaqueFunction(function=setup, kwargs={'profile': profile}),
    ])


def setup_tracking(context, profile):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    if any((output / name).exists() for name in ('tracking.csv', 'tracking_complete.txt', 'tracking_failed.txt')):
        raise ValueError(f'{output} already contains a tracking run; specify a fresh output_dir')
    scene = profile['scene']
    contact_parameters = {key: scene[key] for key in ('stiffness', 'damping', 'tangent_stiffness')}
    start = scene['q_initial_rad']
    initial = json.loads((config / 'iac1_tracking_exp020_initial.json').read_text())
    override = LaunchConfiguration('tracking_config').perform(context)
    settings = Path(override).resolve() if override else config / profile['controller']['tracking_config']
    resolved_config = settings.read_bytes()
    output.mkdir(parents=True, exist_ok=True)
    snapshot = output / 'tracking.conf'
    snapshot.write_bytes(resolved_config)
    trial = {name: float(LaunchConfiguration(name).perform(context))
             for name in ('force_target_N', 'dx_m', 'dz_m')}
    controller_config = output / CONTROLLER_FILE
    name = 'iac1e2_tracking'
    write_controller_config(controller_config, name, 'contact_control_franka/Iac1e2TrackingController',
                            trial | {'output_dir': str(output), 'tracking_config': str(snapshot)},
                            base=config / CONTROLLER_FILE)
    actions, geometry = create_scene(
        output=output, gui=LaunchConfiguration('gui').perform(context) == 'true', q_initial=start,
        step=LaunchConfiguration('physics_step').perform(context), controller_config=controller_config,
        controllers=['joint_state_broadcaster', name], analytic_contact=True,
        contact_parameters=contact_parameters,
    )
    (output / 'tracking_config.json').write_text(json.dumps({
        **trial, **geometry, **contact_parameters, 'q_initial_rad': start,
        'tracking_config_sha256': hashlib.sha256(resolved_config).hexdigest(),
        'initial_pose_source_sha256': initial['source_sha256'] if start == initial['q_initial_rad'] else None,
        'config_file': str(settings),
    }, indent=2) + '\n')
    return actions


def tracking_launch_description():
    profile = load_config('cartesian-iac1e2-exp020-tracking')
    defaults = profile['launch']
    trial = profile['controller']
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value=str(defaults['gui']).lower(), choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value=str(profile['scene']['physics_step'])),
        DeclareLaunchArgument('output_dir', default_value=defaults['output_dir']),
        DeclareLaunchArgument('tracking_config', default_value='',
                              description='Override the shared .conf selected by the case YAML'),
        *[DeclareLaunchArgument(name, default_value=str(trial[name])) for name in ('force_target_N', 'dx_m', 'dz_m')],
        OpaqueFunction(function=setup_tracking, kwargs={'profile': profile}),
    ])
