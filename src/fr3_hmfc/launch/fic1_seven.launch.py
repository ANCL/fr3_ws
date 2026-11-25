"""Shared seven-axis experiments; hardware mode generates official configuration offline by default."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import copy

import numpy as np
import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def sphere_parameters(robot):
    radius = float(robot.find("link[@name='fr3_tool_ball']/collision/geometry/sphere").get('radius'))
    offset = float(robot.find("joint[@name='fr3_tool_ball_joint']/origin").get('xyz').split()[2])
    parts = []
    for name, shift in [('fr3_tool_stem', 0), ('fr3_tool_ball', offset)]:
        inertial = robot.find(f"link[@name='{name}']/inertial")
        origin = inertial.find('origin')
        z = shift + (float(origin.get('xyz').split()[2]) if origin is not None else 0)
        inertia = inertial.find('inertia')
        parts.append((float(inertial.find('mass').get('value')), z,
                      float(inertia.get('ixx')), float(inertia.get('izz'))))
    mass = sum(p[0] for p in parts)
    com = sum(p[0]*p[1] for p in parts)/mass
    return {'tcp_z': offset, 'radius': radius, 'mass': mass, 'com_z': com,
            'ixx': sum(p[2]+p[0]*(p[1]-com)**2 for p in parts),
            'izz': sum(p[3] for p in parts)}


def sphere_initial_pose(robot, q0, tool, config, initial_force):
    def position(q):
        h = np.eye(4)
        for i in range(1, 9):
            origin = robot.find(f"joint[@name='fr3_joint{i}']/origin")
            r, p, y = map(float, origin.get('rpy', '0 0 0').split())
            cr, cp, cy = np.cos([r, p, y]); sr, sp, sy = np.sin([r, p, y])
            a = np.eye(4)
            a[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                         [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
            a[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
            h = h @ a
            if i <= 7:
                c, s = np.cos(q[i-1]), np.sin(q[i-1])
                rotation = np.eye(4); rotation[:2, :2] = [[c, -s], [s, c]]
                h = h @ rotation
        return (h @ np.array([0, 0, tool['tcp_z'], 1]))[[0, 2]]
    target = np.array([0.45, config['plane_z']+tool['radius']-initial_force/config['stiffness']])
    q = np.array(q0, dtype=float)
    for _ in range(20):
        error = target-position(q)
        if np.linalg.norm(error) < 1e-13:
            return q.tolist()
        jac = np.empty((2, 2))
        for col, index in enumerate((1, 3)):
            delta = np.zeros(7); delta[index] = 1e-6
            jac[:, col] = (position(q+delta)-position(q-delta))/2e-6
        q[[1, 3]] += np.linalg.solve(jac, error)
    raise ValueError('Spherical tool initial inverse kinematics did not converge')


def setup(context):
    iac1 = LaunchConfiguration('iac1').perform(context).lower() == 'true'
    kf = float(LaunchConfiguration('force_gain').perform(context))
    ac_gain_arg = LaunchConfiguration('ac1e2_gain').perform(context)
    ac_gain = float(ac_gain_arg) if ac_gain_arg else 0
    initial_angle = float(LaunchConfiguration('initial_angle_deg').perform(context))
    stationary = LaunchConfiguration('stationary_reference').perform(context).lower() == 'true'
    fic2a3 = LaunchConfiguration('fic2a3').perform(context).lower() == 'true'
    sphere = LaunchConfiguration('spherical_tool').perform(context).lower() == 'true'
    contact = LaunchConfiguration('contact').perform(context).lower() == 'true'
    backend = LaunchConfiguration('backend').perform(context)
    if not math.isfinite(kf) or kf < 0:
        raise ValueError('force_gain must be finite and nonnegative')
    if ac_gain_arg and (not math.isfinite(ac_gain) or ac_gain <= 0):
        raise ValueError('ac1e2_gain must be finite and positive')
    if not math.isfinite(initial_angle) or abs(initial_angle) > 20.5:
        raise ValueError('initial_angle_deg must be in [-20.5, 20.5]')
    if (ac_gain > 0 and (iac1 or kf == 0)) or (fic2a3 and (iac1 or kf > 0)):
        raise ValueError('Select one controller mode')
    prefix = ('fic2a3' if fic2a3 else 'ac1e2' if ac_gain > 0 else
              ('iac1e2' if kf > 0 else 'iac1') if iac1 else 'fic1')
    if (iac1 or fic2a3 or kf > 0 or stationary) and not (sphere and contact and backend == 'gazebo'):
        raise ValueError(f'{prefix.upper()} requires spherical-tool contact in Gazebo')
    output_dir = LaunchConfiguration('output_dir').perform(context)
    case = f'{prefix}_fr3_{abs(initial_angle):g}deg'
    output = Path(output_dir or Path.cwd() / 'results' / case / 'gazebo').resolve()
    if kf > 0 and (output / f'{prefix}_controller.csv').exists():
        raise ValueError(f'{output} already contains a run; choose a fresh output_dir')
    controller = f'{prefix}_controller'
    output.mkdir(parents=True, exist_ok=True)
    step = float(LaunchConfiguration('physics_step').perform(context))
    if not 0 < step <= 0.001:
        raise ValueError('physics_step must be in (0, 0.001]')
    package = Path(get_package_share_directory('fr3_hmfc'))
    config = json.loads((package / 'config/fic1_parameters.json').read_text())
    description = str(Path(get_package_share_directory('franka_description')) / 'robots/fr3/fr3.urdf.xacro')
    mappings = {'hand': 'false', 'connected_to': '', 'include_self_collision_geometry': 'false'}
    bare = xacro.process_file(description, mappings={**mappings, 'no_prefix': 'true'}).toxml()
    (output / f'{prefix}_model.urdf').write_text(bare)
    robot_description = str(package / 'config/fr3_sphere.urdf.xacro') if sphere else description
    robot = ET.fromstring(xacro.process_file(robot_description, mappings=mappings).toxml())
    tool = sphere_parameters(robot) if sphere else {}
    if sphere:
        loaded = copy.deepcopy(robot)
        for element in loaded.iter():
            for key in ('name', 'link'):
                if element.get(key, '').startswith('fr3_'):
                    element.set(key, element.get(key)[4:])
        (output / f'{prefix}_loaded_model.urdf').write_text(ET.tostring(loaded, encoding='unicode'))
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
    if backend not in ('gazebo', 'hardware'):
        raise ValueError('backend must be gazebo or hardware')
    if sphere and backend != 'gazebo':
        raise ValueError('The spherical tool case uses the Gazebo backend')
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
    initial_force = float(config['initial_preload']) if contact else 0.0
    if sphere:
        q0 = sphere_initial_pose(robot, q0, tool, config, initial_force)
        for key in ('tcp_z', 'mass', 'com_z', 'ixx', 'izz'):
            ET.SubElement(control.find('hardware'), 'param', name=f'tool_{key}').text = str(tool[key])
    for i in range(1, 8):
        control.find(f"joint[@name='fr3_joint{i}']/state_interface[@name='position']/param").text = str(q0[i-1])
    if backend == 'gazebo':
        ET.SubElement(control.find('hardware'), 'param', name='initial_normal_force').text = str(initial_force)
        if kf > 0:
            ET.SubElement(control.find('hardware'), 'param', name='seed_force_from_preload').text = 'true'
    params = {
        'controller_manager': {'ros__parameters': {'update_rate': config['control_rate'],
            controller: {'type': 'fr3_hmfc/Fic1SevenController'},
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}},
        controller: {'ros__parameters': {'output_dir': str(output), 'desired_force': 10.0 if contact else 0.0,
            'iac1': iac1, 'initial_normal_force': initial_force, 'normal_position': config['plane_z']+tool.get('radius', 0)}},
    }
    if fic2a3:
        params[controller]['ros__parameters']['fic2a3'] = True
    if kf > 0:
        params[controller]['ros__parameters']['force_gain'] = kf
    if iac1 or ac_gain > 0:
        params[controller]['ros__parameters']['initial_angle_deg'] = initial_angle
    if ac_gain > 0:
        params[controller]['ros__parameters']['ac1e2_gain'] = ac_gain
    if stationary:
        params[controller]['ros__parameters']['stationary_reference'] = True
    (output / f'{prefix}_controllers.yaml').write_text(yaml.safe_dump(params))
    if backend == 'hardware':
        urdf = ET.tostring(robot, encoding='unicode')
        (output / f'{prefix}_robot.urdf').write_text(urdf)
        if LaunchConfiguration('connect').perform(context).lower() != 'true':
            return []
        if not LaunchConfiguration('robot_ip').perform(context):
            raise ValueError('robot_ip is required for a hardware connection')
        return [Node(package='controller_manager', executable='ros2_control_node',
                     parameters=[params['controller_manager']['ros__parameters'], str(output / f'{prefix}_controllers.yaml')]),
                Node(package='robot_state_publisher', executable='robot_state_publisher',
                     parameters=[{'robot_description': urdf}]),
                Node(package='controller_manager', executable='spawner',
                     arguments=['joint_state_broadcaster', controller, '--activate-as-group'])]
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(output / f'{prefix}_controllers.yaml')
    plugin = ET.SubElement(gazebo, 'plugin',
        filename=str(Path(get_package_prefix('fr3_hmfc')) / 'lib/libfic1_seven_contact.so'),
        name='fr3_hmfc::Fic1SevenContact')
    ET.SubElement(plugin, 'model_urdf').text = str(output / f'{prefix}_model.urdf')
    ET.SubElement(plugin, 'contact_enabled').text = str(contact).lower()
    ET.SubElement(plugin, 'tool_tcp_z').text = str(tool.get('tcp_z', 0))
    ET.SubElement(plugin, 'sphere_radius').text = str(tool.get('radius', 0))
    ET.SubElement(plugin, 'output_file').text = str(output / f'{prefix}_contact.csv')
    urdf = ET.tostring(robot, encoding='unicode')
    (output / f'{prefix}_robot.urdf').write_text(urdf)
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
    (output / f'{prefix}_world.sdf').write_text(world)
    (output / f'{prefix}_run_config.json').write_text(json.dumps({**config, 'physics_step': step, 'contact': contact,
        'startup_s': 1, 'posture_kp': 100, 'posture_kv': 20, 'initial_normal_force': initial_force,
        'spherical_tool': sphere, 'tool': tool, 'q_initial': q0,
        **({'controller': prefix} if iac1 or fic2a3 or kf > 0 else {}),
        **({'kf': kf, 'initial_angle_deg': initial_angle if iac1 or ac_gain > 0 else 0,
            'stationary_reference': stationary} if kf > 0 else {}),
        **({'ac1e2_gain': ac_gain} if ac_gain > 0 else {})}, indent=2))
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(get_package_share_directory('franka_description'))
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    gz = ExecuteProcess(cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) +
                        [str(output / f'{prefix}_world.sdf')], output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'fic1', '-name', 'fic1_fr3', '-file', str(output / f'{prefix}_robot.urdf')])
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=['joint_state_broadcaster', controller, '--activate-as-group',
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
        DeclareLaunchArgument('spherical_tool', default_value='false'),
        DeclareLaunchArgument('iac1', default_value='false'),
        DeclareLaunchArgument('force_gain', default_value='0'),
        DeclareLaunchArgument('ac1e2_gain', default_value=''),
        DeclareLaunchArgument('initial_angle_deg', default_value='-20'),
        DeclareLaunchArgument('stationary_reference', default_value='false'),
        DeclareLaunchArgument('fic2a3', default_value='false'),
        DeclareLaunchArgument('contact', default_value='true'),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('connect', default_value='false'),
        DeclareLaunchArgument('physics_step', default_value='0.0001'),
        DeclareLaunchArgument('gui', default_value='false'), OpaqueFunction(function=setup)])
