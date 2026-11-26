"""Articulated Gazebo model for hardware run 020 at its recorded starting pose."""
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup_regulation(config, robot, gazebo, hardware, world, output, params):
    ee = robot.find("joint[@name='fr3_020_software_ee_joint']/origin")
    sphere = robot.find("joint[@name='fr3_020_sphere_center_joint']/origin")
    stem = robot.find("joint[@name='fr3_020_tool_stem_joint']/origin")
    cylinder = robot.find("link[@name='fr3_020_tool_stem']/collision/geometry/cylinder")
    ball = robot.find("link[@name='fr3_020_sphere_center']")
    table = world.find(".//model[@name='tracking_020_table']")
    top = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2])/2

    parts = []
    for joint in robot.findall("joint[@type='fixed']"):
        child = joint.find('child').get('link')
        if joint.find('parent').get('link') != 'fr3_link8' or not child.startswith('fr3_020_'):
            continue
        inertia = robot.find(f"link[@name='{child}']/inertial")
        if inertia is not None:
            center = np.fromstring(joint.find('origin').get('xyz'), sep=' ')
            tensor = [float(inertia.find('inertia').get(key)) for key in ('ixx', 'iyy', 'izz')]
            parts.append((float(inertia.find('mass').get('value')), center, tensor))
    mass = sum(m for m, _, _ in parts)
    center = sum(m*r for m, r, _ in parts)/mass
    tensor = np.zeros((3, 3))
    for m, r, diagonal in parts:
        delta = r-center
        tensor += np.diag(diagonal) + m*(np.dot(delta, delta)*np.eye(3)-np.outer(delta, delta))
    np.testing.assert_allclose(center[:2], 0, atol=1e-12)
    np.testing.assert_allclose(tensor, np.diag(tensor.diagonal()), atol=1e-12)
    hardware.find('plugin').text = 'fr3_hmfc/Fic1SevenHardware'
    for key, value in {
        'robot_type': 'fr3', 'initial_normal_force': params['preload_N'],
        'seed_force_from_preload': 'true', 'tool_tcp_z': ee.get('xyz').split()[2],
        'tool_mass': mass, 'tool_com_z': center[2], 'tool_ixx': tensor[0, 0],
        'tool_iyy': tensor[1, 1], 'tool_izz': tensor[2, 2],
    }.items():
        ET.SubElement(hardware, 'param', name=key).text = str(value)

    # The contact plugin applies the sphere wrench; leave the other collision bodies in place.
    collision = ball.find('collision')
    radius = float(collision.find('geometry/sphere').get('radius'))
    ball.remove(collision)
    for joint in robot.findall("joint[@type='revolute']"):
        for dynamics in joint.findall('dynamics'):
            joint.remove(dynamics)
    fr3 = Path(get_package_share_directory('franka_description')) / 'robots/fr3/fr3.urdf.xacro'
    bare = xacro.process_file(str(fr3), mappings={'hand': 'false', 'no_prefix': 'true',
                                                'include_self_collision_geometry': 'false'})
    bare_path = output / 'regulation_bare_model.urdf'
    bare_path.write_text(bare.toxml())
    libdir = Path(get_package_prefix('fr3_hmfc')) / 'lib'
    contact = ET.SubElement(gazebo, 'plugin', filename=str(libdir / 'libfic1_seven_contact.so'),
                            name='fr3_hmfc::Fic1SevenContact')
    midpoint = float(stem.get('xyz').split()[2])
    half_length = float(cylinder.get('length'))/2
    for key, value in {
        'model_urdf': bare_path, 'contact_enabled': 'true', 'output_file': output / 'contact.csv',
        'tool_tcp_z': sphere.get('xyz').split()[2], 'sphere_radius': radius, 'plane_z': top,
        'stem_start_z': midpoint-half_length, 'stem_end_z': midpoint+half_length,
        'stem_radius': cylinder.get('radius'),
        'friction_mu': params['friction_mu'], 'tangent_disturbance_N': params['tangent_disturbance_N'],
    }.items():
        ET.SubElement(contact, key).text = str(value)

    name = 'iac1e2_regulation'
    controllers = yaml.safe_load((config/'iac1_tracking_020_controllers.yaml').read_text())
    controllers['controller_manager']['ros__parameters'][name] = {
        'type': 'fr3_hmfc/Iac1e2RegulationController'}
    controllers[name] = {'ros__parameters': {'output_dir': str(output), **{
        key: params[key] for key in ('preload_N', 'desired_force_N', 'force_gain',
                                     'adaptation_gain', 'duration_s', 'force_ramp_s', 'held_joint')}}}
    (output/'iac1_tracking_020_controllers.yaml').write_text(yaml.safe_dump(controllers))
    (output/'regulation_config.json').write_text(json.dumps({
        **params, 'plane_z_m': top, 'sphere_radius_m': radius, 'tool_mass_kg': mass,
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
    }, indent=2)+'\n')
    return name


def setup(context):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config'
    regulation = LaunchConfiguration('regulation').perform(context) == 'true'
    default_output = Path.cwd() / 'results/iac1_tracking_020' / ('regulation' if regulation else 'model')
    output = Path(LaunchConfiguration('output_dir').perform(context) or default_output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    fixture = 'iac1e2_020_regulation.json' if regulation else 'iac1_tracking_020_initial.json'
    params = json.loads((config / fixture).read_text())
    for argument, key in [('friction_mu', 'friction_mu'),
                          ('tangent_disturbance', 'tangent_disturbance_N')]:
        value = float(LaunchConfiguration(argument).perform(context))
        if not math.isfinite(value) or value < 0 or (value > 0 and not regulation):
            raise ValueError(f'{argument} must be nonnegative and requires regulation:=true when nonzero')
        params[key] = value
    q_initial = params['q_initial_rad']
    step = LaunchConfiguration('physics_step').perform(context)
    if not 0 < float(step) <= 0.001:
        raise ValueError('physics_step must be in (0, 0.001] s')
    if regulation and any((output/name).exists() for name in ('regulation.csv', 'regulation_complete.txt')):
        raise ValueError(f'{output} already contains a regulation run; specify a fresh output_dir')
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
    gazebo_config = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gazebo_config, 'plugin',
                           filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    controller_yaml = output / 'iac1_tracking_020_controllers.yaml'
    world_path = output / 'iac1_tracking_020.world.sdf'
    world = ET.parse(config / world_path.name)
    world.find('world/physics/max_step_size').text = step
    world.write(world_path, encoding='unicode')
    controllers = ['joint_state_broadcaster']
    if regulation:
        controllers.append(setup_regulation(config, robot, gazebo_config, hardware, world, output, params))
    else:
        shutil.copyfile(config / controller_yaml.name, controller_yaml)
    ET.SubElement(plugin, 'parameters').text = str(controller_yaml)
    ET.SubElement(plugin, 'hold_joints').text = 'true'
    model = ET.tostring(robot, encoding='unicode')
    model_path = output / 'fr3_iac1_tracking_020.urdf'
    model_path.write_text(model)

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
                       arguments=[*controllers, '--activate-as-group', '--controller-manager-timeout', '30'],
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
        DeclareLaunchArgument('regulation', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('physics_step', default_value='0.00005'),
        DeclareLaunchArgument('friction_mu', default_value='0'),
        DeclareLaunchArgument('tangent_disturbance', default_value='0'),
        DeclareLaunchArgument('output_dir', default_value=''),
        OpaqueFunction(function=setup),
    ])
