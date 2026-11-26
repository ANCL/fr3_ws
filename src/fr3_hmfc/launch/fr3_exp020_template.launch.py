"""Launch or include the exp020 Gazebo robot, tool, table, and ROS 2 interfaces."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.gazebo_exp020 import CONTROLLER_FILE, create_scene
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    initial_state = Path(arg('initial_state_file') or config / 'iac1_tracking_exp020_initial.json')
    controller_config = Path(arg('controller_config') or config / CONTROLLER_FILE)
    actions, _ = create_scene(
        output=Path(arg('output_dir')).resolve(),
        gui=arg('gui') == 'true',
        q_initial=json.loads(initial_state.read_text())['q_initial_rad'],
        step=arg('physics_step'),
        controller_config=controller_config,
        controllers=arg('controllers').split(),
        analytic_contact=arg('contact_backend') == 'analytic',
        preload=float(arg('preload')),
        friction_mu=float(arg('friction_mu')),
        tangent_disturbance=float(arg('tangent_disturbance')),
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/fr3_exp020_template')),
        DeclareLaunchArgument('physics_step', default_value='0.00005',
                              description='Gazebo physics step in seconds'),
        DeclareLaunchArgument('initial_state_file', default_value='',
                              description='JSON with seven q_initial_rad values, defaults to exp020'),
        DeclareLaunchArgument('controller_config', default_value='',
                              description='ROS 2 controller YAML, defaults to joint-state broadcasting'),
        DeclareLaunchArgument('controllers', default_value='joint_state_broadcaster',
                              description='Space-separated controller names to activate'),
        DeclareLaunchArgument('contact_backend', default_value='native', choices=['native', 'analytic']),
        DeclareLaunchArgument('preload', default_value='0',
                              description='Initial normal preload in N for the analytic backend'),
        DeclareLaunchArgument('friction_mu', default_value='0'),
        DeclareLaunchArgument('tangent_disturbance', default_value='0',
                              description='Analytic contact-test disturbance amplitude in N'),
        OpaqueFunction(function=setup),
    ])
