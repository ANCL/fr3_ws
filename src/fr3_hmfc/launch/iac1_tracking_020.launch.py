"""Articulated Gazebo model for hardware run 020 at its recorded starting pose."""
import json
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    q_initial = json.loads((config / 'iac1_tracking_020_initial.json').read_text())['q_initial_rad']
    document = xacro.process_file(str(config / 'fr3_iac1_tracking_020.urdf.xacro'),
                                 mappings={'hand': 'false', 'connected_to': 'world',
                                           'include_self_collision_geometry': 'false'})
    robot = ET.fromstring(document.toxml())

    control = ET.SubElement(robot, 'ros2_control', name='Tracking020Gazebo', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for i, angle in enumerate(q_initial, start=1):
        joint = ET.SubElement(control, 'joint', name=f'fr3_joint{i}')
        ET.SubElement(joint, 'command_interface', name='effort')
        position = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(position, 'param', name='initial_value').text = str(angle)
        ET.SubElement(joint, 'state_interface', name='velocity')
        ET.SubElement(joint, 'state_interface', name='effort')
    plugin = ET.SubElement(ET.SubElement(robot, 'gazebo'), 'plugin',
                           filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    controller_yaml = output / 'iac1_tracking_020_controllers.yaml'
    shutil.copyfile(config / controller_yaml.name, controller_yaml)
    ET.SubElement(plugin, 'parameters').text = str(controller_yaml)
    ET.SubElement(plugin, 'hold_joints').text = 'true'
    model = ET.tostring(robot, encoding='unicode')
    model_path = output / 'fr3_iac1_tracking_020.urdf'
    model_path.write_text(model)
    world_path = output / 'iac1_tracking_020.world.sdf'
    shutil.copyfile(config / world_path.name, world_path)

    resources = [str(Path(get_package_share_directory('franka_description')).parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) + [str(world_path)],
        additional_env={'GZ_SIM_RESOURCE_PATH': os.pathsep.join(resources)}, output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'iac1_tracking_020', '-name', 'fr3_tracking_020',
                            '-file', str(model_path)], output='screen')
    broadcaster = Node(package='controller_manager', executable='spawner',
                       arguments=['joint_state_broadcaster', '--controller-manager-timeout', '30'],
                       output='screen')

    def on_spawn_exit(event, _context):
        if event.returncode == 0:
            return [broadcaster]
        return [Shutdown(reason='Could not spawn the FR3 tracking 020 model')]

    return [
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=on_spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=gazebo,
                                           on_exit=[Shutdown(reason='Gazebo exited')])),
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': model, 'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/iac1_tracking_020/model')),
        OpaqueFunction(function=setup),
    ])
