"""Official FR3 bodies, five exact locks, two effort commands and point contact."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def transform(origin):
    r, p, y = map(float, origin.get('rpy', '0 0 0').split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    h = np.eye(4)
    h[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    h[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
    return h


def setup(context):
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    step = float(LaunchConfiguration('physics_step').perform(context))
    if not 0 < step <= 0.001:
        raise ValueError('physics_step must be in (0, 0.001]')
    package = Path(get_package_share_directory('fr3_hmfc'))
    config = json.loads((package / 'config/fic1_parameters.json').read_text())
    description = str(Path(get_package_share_directory('franka_description')) / 'robots/fr3/fr3.urdf.xacro')
    mappings = {'hand': 'false', 'connected_to': '', 'include_self_collision_geometry': 'false'}
    bare = xacro.process_file(description, mappings={**mappings, 'no_prefix': 'true'}).toxml()
    (output / 'fic1_model.urdf').write_text(bare)
    robot = ET.fromstring(xacro.process_file(description, mappings=mappings).toxml())
    for link in robot.findall('link'):
        for collision in link.findall('collision'):
            link.remove(collision)
    # The MATLAB plant uses ideal joints, so omit the description's dry friction.
    for joint in robot.findall('joint'):
        for dynamics in joint.findall('dynamics'):
            joint.remove(dynamics)
    for i in (1, 3, 5, 6, 7):
        joint = robot.find(f"joint[@name='fr3_joint{i}']")
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'safety_controller', 'dynamics'):
            for element in joint.findall(tag):
                joint.remove(element)
        if i == 6:
            joint.find('origin').set('rpy', f'{math.pi/2} {-math.pi/2} 0')
    offset = np.eye(4)
    for i in (5, 6, 7, 8):
        offset = offset @ transform(robot.find(f"joint[@name='fr3_joint{i}']/origin"))
    ET.SubElement(robot, 'link', name='world')
    anchor = ET.SubElement(robot, 'joint', name='fic1_world_joint', type='fixed')
    ET.SubElement(anchor, 'parent', link='world')
    ET.SubElement(anchor, 'child', link='fr3_link0')
    control = ET.SubElement(robot, 'ros2_control', name='Fic1Gazebo', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'fr3_hmfc/Fic1Hardware'
    for i in (2, 4):
        joint = ET.SubElement(control, 'joint', name=f'fr3_joint{i}')
        ET.SubElement(joint, 'command_interface', name='effort')
        position = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(position, 'param', name='initial_value').text = str(config[f'q{i}_initial'])
        ET.SubElement(joint, 'state_interface', name='velocity')
        ET.SubElement(joint, 'state_interface', name='effort')
    params = {
        'controller_manager': {'ros__parameters': {'update_rate': config['control_rate'],
            'fic1_controller': {'type': 'fr3_hmfc/Fic1Controller'},
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}},
        'fic1_controller': {'ros__parameters': {'model_urdf': str(output / 'fic1_model.urdf'),
                                             'output_dir': str(output)}},
    }
    (output / 'fic1_controllers.yaml').write_text(yaml.safe_dump(params))
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(output / 'fic1_controllers.yaml')
    plugin = ET.SubElement(gazebo, 'plugin',
        filename=str(Path(get_package_prefix('fr3_hmfc')) / 'lib/libfic1_contact.so'),
        name='fr3_hmfc::Fic1Contact')
    ET.SubElement(plugin, 'tip_offset').text = ' '.join(map(str, offset[:3, 3]))
    ET.SubElement(plugin, 'output_file').text = str(output / 'fic1_contact.csv')
    urdf = ET.tostring(robot, encoding='unicode')
    (output / 'fic1_robot.urdf').write_text(urdf)
    world = f'''<sdf version="1.9"><world name="fic1">
      <physics name="fic1_physics" type="ignored"><max_step_size>{step}</max_step_size>
        <real_time_factor>1</real_time_factor></physics><gravity>0 0 -9.81</gravity>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <light name="sun" type="directional"><pose>0 0 3 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse>
        <direction>-0.3 -0.4 -1</direction><cast_shadows>true</cast_shadows></light>
      <model name="fic1_surface"><static>true</static><pose>0.6 0 0.18 0 0 0</pose>
        <link name="surface"><visual name="plane"><geometry><box><size>0.7 0.45 0.04</size></box></geometry>
          <material><diffuse>0.3 0.5 0.6 1</diffuse></material></visual></link></model>
      </world></sdf>'''
    (output / 'fic1_world.sdf').write_text(world)
    (output / 'fic1_run_config.json').write_text(json.dumps({**config, 'physics_step': step}, indent=2))
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(get_package_share_directory('franka_description'))
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) +
                        [str(output / 'fic1_world.sdf')], output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'fic1', '-name', 'fic1_fr3', '-file', str(output / 'fic1_robot.urdf')])
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=['joint_state_broadcaster', 'fic1_controller', '--activate-as-group',
                              '--controller-manager-timeout', '60'], output='screen')
    return [gz,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        spawn, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/fic1_fr3_20deg/gazebo')),
        DeclareLaunchArgument('physics_step', default_value='0.0001'),
        DeclareLaunchArgument('gui', default_value='false'), OpaqueFunction(function=setup)])
