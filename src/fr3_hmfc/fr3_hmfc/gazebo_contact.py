"""Assemble the spherical-tool contact scene or the offline FR3 hardware configuration."""
import copy
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fr3_hmfc.controller_config import load_config, write_controller_config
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


def sphere_initial_pose(robot, q0, tool, scene, initial_force):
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
    target = np.array([scene['sphere_initial_x_m'], scene['plane_z']+tool['radius']-initial_force/scene['stiffness']])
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


INTRINSIC_OPTIONS = {
    'intrinsic_setpoint_m': float, 'intrinsic_kick_m': float, 'intrinsic_activation_s': float,
    'intrinsic_initial_position_error_m': float, 'duration_s': float,
    'intrinsic_sector_deg': float, 'ac2e2_gain': float, 'adaptation_gain': float,
    'intrinsic_update': str,
    'force_noise_std_N': float, 'force_delay_samples': int, 'force_noise_seed': int,
}


def setup(context, scene, tuning, hardware):
    intrinsic_mode = tuning.get('intrinsic_mode')
    if intrinsic_mode:
        tuning = tuning | {key: convert(LaunchConfiguration(key).perform(context))
                           for key, convert in INTRINSIC_OPTIONS.items()}
    iac1 = LaunchConfiguration('iac1').perform(context).lower() == 'true'
    kf = float(LaunchConfiguration('force_gain').perform(context))
    ac_gain_arg = LaunchConfiguration('ac1e2_gain').perform(context)
    ac_gain = float(ac_gain_arg) if ac_gain_arg else 0
    initial_angle = float(LaunchConfiguration('initial_angle_deg').perform(context))
    stationary = LaunchConfiguration('stationary_reference').perform(context).lower() == 'true'
    fic2a3 = LaunchConfiguration('fic2a3').perform(context).lower() == 'true'
    contact = LaunchConfiguration('contact').perform(context).lower() == 'true'
    if not math.isfinite(kf) or kf < 0:
        raise ValueError('force_gain must be finite and nonnegative')
    if ac_gain_arg and (not math.isfinite(ac_gain) or ac_gain <= 0):
        raise ValueError('ac1e2_gain must be finite and positive')
    if not math.isfinite(initial_angle) or abs(initial_angle) > 20.5:
        raise ValueError('initial_angle_deg must be in [-20.5, 20.5]')
    if (ac_gain > 0 and (iac1 or kf == 0)) or (fic2a3 and (iac1 or kf > 0)):
        raise ValueError('Select one controller mode')
    prefix = intrinsic_mode or ('fic2a3' if fic2a3 else 'ac1e2' if ac_gain > 0 else
              ('iac1e2' if kf > 0 else 'iac1') if iac1 else 'fic1')
    if (intrinsic_mode or iac1 or fic2a3 or kf > 0 or stationary) and (hardware or not contact):
        raise ValueError(f'{prefix.upper()} requires spherical-tool contact in Gazebo')
    output_dir = LaunchConfiguration('output_dir').perform(context)
    case = f'{prefix}_fr3_{abs(initial_angle):g}deg'
    output = Path(output_dir or Path.cwd() / 'results' / case / 'gazebo').resolve()
    if (intrinsic_mode or kf > 0) and (output / f'{prefix}_controller.csv').exists():
        raise ValueError(f'{output} already contains a run; choose a fresh output_dir')
    controller = f'{prefix}_controller'
    output.mkdir(parents=True, exist_ok=True)
    package = Path(get_package_share_directory('fr3_hmfc'))
    mappings = {'hand': 'false', 'connected_to': '', 'include_self_collision_geometry': 'false'}
    description = Path(get_package_share_directory('franka_description')) / 'robots/fr3/fr3.urdf.xacro'
    bare = xacro.process_file(str(description), mappings={**mappings, 'no_prefix': 'true'}).toxml()
    (output / f'{prefix}_model.urdf').write_text(bare)
    robot_ip = LaunchConfiguration('robot_ip').perform(context) if hardware else ''
    official = package / 'config/fr3_hardware.urdf.xacro'
    real = ET.fromstring(xacro.process_file(str(official), mappings={**mappings,
        'robot_type': 'fr3', 'robot_ip': robot_ip, 'use_fake_hardware': 'false'}).toxml())
    control = real.find('ros2_control')

    q0 = scene['q_initial_rad']
    if len(q0) != 7 or any(not math.isfinite(angle) for angle in q0):
        raise ValueError('q_initial_rad must provide seven finite joint angles')
    initial_force = float(scene['initial_preload']) if contact else 0.0
    normal_position = scene['plane_z']
    robot = real
    if not hardware:
        step = float(LaunchConfiguration('physics_step').perform(context))
        if not 0 < step <= 0.001:
            raise ValueError('physics_step must be in (0, 0.001]')
        robot = ET.fromstring(xacro.process_file(str(package / 'config/fr3_sphere.urdf.xacro'),
                                                mappings=mappings).toxml())
        tool = sphere_parameters(robot)
        normal_position += tool['radius']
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
        robot.append(control)
        interface = control.find('hardware')
        interface.find('plugin').text = 'fr3_hmfc/Fic1Hardware'
        q0 = sphere_initial_pose(robot, q0, tool, scene, initial_force)
        for key in ('tcp_z', 'mass', 'com_z', 'ixx', 'izz'):
            ET.SubElement(interface, 'param', name=f'tool_{key}').text = str(tool[key])
        ET.SubElement(interface, 'param', name='initial_normal_force').text = str(initial_force)
        if intrinsic_mode or kf > 0:
            ET.SubElement(interface, 'param', name='seed_force_from_preload').text = 'true'

    for i, angle in enumerate(q0, start=1):
        control.find(f"joint[@name='fr3_joint{i}']/state_interface[@name='position']/param").text = str(angle)
    controller_path = output / f'{prefix}_controllers.yaml'
    controller_parameters = {
        **tuning, 'output_dir': str(output), 'desired_force': tuning['desired_force'] if contact else 0.0,
        'iac1': iac1, 'fic2a3': fic2a3, 'force_gain': kf, 'ac1e2_gain': float(ac_gain),
        'initial_angle_deg': initial_angle, 'stationary_reference': stationary,
        'initial_normal_force': initial_force, 'normal_position': normal_position,
    }
    params = write_controller_config(controller_path, controller, 'fr3_hmfc/Fic1Controller',
                                     controller_parameters, scene['control_rate'])
    if hardware:
        urdf = ET.tostring(robot, encoding='unicode')
        (output / f'{prefix}_robot.urdf').write_text(urdf)
        if LaunchConfiguration('connect').perform(context).lower() != 'true':
            return []
        if not robot_ip:
            raise ValueError('robot_ip is required for a hardware connection')
        return [Node(package='controller_manager', executable='ros2_control_node',
                     parameters=[params['controller_manager']['ros__parameters'], str(controller_path)]),
                Node(package='robot_state_publisher', executable='robot_state_publisher',
                     parameters=[{'robot_description': urdf}]),
                Node(package='controller_manager', executable='spawner',
                     arguments=['joint_state_broadcaster', controller, '--activate-as-group'])]
    gazebo = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo, 'plugin', filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(controller_path)
    plugin = ET.SubElement(gazebo, 'plugin',
        filename=str(Path(get_package_prefix('fr3_hmfc')) / 'lib/libfic1_contact.so'),
        name='fr3_hmfc::Fic1Contact')
    ET.SubElement(plugin, 'model_urdf').text = str(output / f'{prefix}_model.urdf')
    ET.SubElement(plugin, 'contact_enabled').text = str(contact).lower()
    ET.SubElement(plugin, 'tool_tcp_z').text = str(tool['tcp_z'])
    ET.SubElement(plugin, 'sphere_radius').text = str(tool['radius'])
    if intrinsic_mode:
        ET.SubElement(plugin, 'log_sliding_distance').text = 'true'
    for key in ('plane_z', 'stiffness', 'damping'):
        ET.SubElement(plugin, key).text = str(scene[key])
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
      <model name="fic1_surface"><static>true</static><pose>0.6 0 {scene['plane_z']-0.02} 0 0 0</pose>
        <link name="surface"><visual name="plane"><geometry><box><size>0.7 0.45 0.04</size></box></geometry>
          <material><diffuse>0.3 0.5 0.6 1</diffuse></material></visual></link></model>
      </world></sdf>'''
    (output / f'{prefix}_world.sdf').write_text(world)
    # Keep field names used by the MATLAB comparison and plotting scripts.
    metadata = {key: scene[key] for key in ('scenario', 'control_rate',
                                            'stiffness', 'damping', 'plane_z', 'initial_preload')}
    metadata.update(
        q2_initial=scene['q_initial_rad'][1], q4_initial=scene['q_initial_rad'][3],
        duration=tuning['duration_s'], kp=tuning['motion_kp'], kv=tuning['motion_kv'],
        fd=tuning['desired_force'], kf=kf, physics_step=step, contact=contact,
        startup_s=tuning['startup_s'], posture_kp=tuning['posture_kp'], posture_kv=tuning['posture_kv'],
        initial_normal_force=initial_force, spherical_tool=True, tool=tool, q_initial=q0,
    )
    if iac1 or fic2a3 or kf > 0:
        metadata['controller'] = prefix
    if kf > 0:
        metadata.update(initial_angle_deg=initial_angle if iac1 or ac_gain > 0 else 0,
                        stationary_reference=stationary)
    if intrinsic_mode:
        metadata.update({key: tuning[key] for key in INTRINSIC_OPTIONS})
        metadata.update(controller=intrinsic_mode, initial_angle_deg=initial_angle)
    if ac_gain > 0:
        metadata['ac1e2_gain'] = ac_gain
    (output / f'{prefix}_run_config.json').write_text(json.dumps(metadata, indent=2))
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


def launch_description(case):
    common = load_config('cartesian-fic1-contact')
    profile = load_config(case)
    hardware = case == 'cartesian-fic1-hardware'
    scene = common['scene'] | profile.get('scene', {})
    settings = profile.get('controller', {})
    intrinsic = (load_config('cartesian-intrinsic-sphere')['controller']
                 if 'intrinsic_mode' in settings else {})
    tuning = common['controller'] | intrinsic | settings
    options = common['launch'] | profile['launch'] | {
        key: tuning[key] for key in ('iac1', 'fic2a3', 'force_gain', 'ac1e2_gain',
                                     'initial_angle_deg', 'stationary_reference')
    }
    if intrinsic:
        options.update({key: tuning[key] for key in INTRINSIC_OPTIONS})
    if hardware:
        options.pop('gui')
    else:
        options['physics_step'] = scene['physics_step']
    if options['ac1e2_gain'] == 0:
        options['ac1e2_gain'] = ''
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=str(value).lower() if isinstance(value, bool)
                                else str(value)) for name, value in options.items()],
        OpaqueFunction(function=setup, kwargs={'scene': scene, 'tuning': tuning, 'hardware': hardware}),
    ])
