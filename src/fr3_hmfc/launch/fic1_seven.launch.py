"""Seven-axis FIC1; hardware mode generates official configuration offline by default."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    ET.SubElement(robot, 'link', name='world')
    anchor = ET.SubElement(robot, 'joint', name='fic1_world_joint', type='fixed')
    ET.SubElement(anchor, 'parent', link='world')
    ET.SubElement(anchor, 'child', link='fr3_link0')
    backend = LaunchConfiguration('backend').perform(context)
    if backend not in ('gazebo', 'hardware'):
        raise ValueError('backend must be gazebo or hardware')
    official = package / 'config/fr3_hardware.urdf.xacro'
    real = ET.fromstring(xacro.process_file(str(official), mappings={**mappings,
        'robot_type': 'fr3', 'robot_ip': LaunchConfiguration('robot_ip').perform(context),
        'use_fake_hardware': 'false'}).toxml())
    control = real.find('ros2_control')
    if backend == 'hardware':
        robot = real
    else:
        robot.append(control)
        control.find('hardware/plugin').text = 'fr3_hmfc/Fic1SevenHardware'
    q0 = [0, config['q2_initial'], 0, config['q4_initial'], 0, math.pi/2, 0]
    for i in range(1, 8):
        control.find(f"joint[@name='fr3_joint{i}']/state_interface[@name='position']/param").text = str(q0[i-1])
    contact = LaunchConfiguration('contact').perform(context).lower() == 'true'
    initial_force = float(config['initial_preload']) if contact else 0.0
    if backend == 'gazebo':
        ET.SubElement(control.find('hardware'), 'param', name='initial_normal_force').text = str(initial_force)
    params = {
        'controller_manager': {'ros__parameters': {'update_rate': config['control_rate'],
            'fic1_controller': {'type': 'fr3_hmfc/Fic1SevenController'},
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}},
        'fic1_controller': {'ros__parameters': {'output_dir': str(output), 'desired_force': 10.0 if contact else 0.0, 'initial_normal_force': initial_force}},
    }
    (output / 'fic1_controllers.yaml').write_text(yaml.safe_dump(params))
    if backend == 'hardware':
        urdf = ET.tostring(robot, encoding='unicode')
        (output / 'fic1_robot.urdf').write_text(urdf)
        if LaunchConfiguration('connect').perform(context).lower() != 'true':
            return []
        if not LaunchConfiguration('robot_ip').perform(context):
            raise ValueError('robot_ip is required for a hardware connection')
        return [Node(package='controller_manager', executable='ros2_control_node',
                     parameters=[params['controller_manager']['ros__parameters'], str(output / 'fic1_controllers.yaml')]),
                Node(package='robot_state_publisher', executable='robot_state_publisher',
                     parameters=[{'robot_description': urdf}]),
                Node(package='controller_manager', executable='spawner',
                     arguments=['joint_state_broadcaster', 'fic1_controller', '--activate-as-group'])]
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(output / 'fic1_controllers.yaml')
    plugin = ET.SubElement(gazebo, 'plugin',
        filename=str(Path(get_package_prefix('fr3_hmfc')) / 'lib/libfic1_seven_contact.so'),
        name='fr3_hmfc::Fic1SevenContact')
    ET.SubElement(plugin, 'model_urdf').text = str(output / 'fic1_model.urdf')
    ET.SubElement(plugin, 'contact_enabled').text = str(contact).lower()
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
    (output / 'fic1_run_config.json').write_text(json.dumps({**config, 'physics_step': step, 'contact': contact, 'startup_s': 1, 'posture_kp': 100, 'posture_kv': 20, 'initial_normal_force': initial_force}, indent=2))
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
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/fic1_fr3_offline_hardware/gazebo')),
        DeclareLaunchArgument('backend', default_value='gazebo'),
        DeclareLaunchArgument('contact', default_value='true'),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('connect', default_value='false'),
        DeclareLaunchArgument('physics_step', default_value='0.0001'),
        DeclareLaunchArgument('gui', default_value='false'), OpaqueFunction(function=setup)])
