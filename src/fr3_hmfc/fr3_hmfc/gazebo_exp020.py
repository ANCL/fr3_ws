"""Assemble and launch Gazebo scenes based on the exp020 model."""
import json
import math
import os
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from fr3_hmfc.controller_config import load_config
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLER_FILE = 'iac1_tracking_exp020_controllers.yaml'


def _configure_analytic_contact(robot, gazebo, hardware, world, output,
                                preload, friction_mu, tangent_disturbance, contact_parameters):
    ee = robot.find("joint[@name='fr3_exp020_software_ee_joint']/origin")
    sphere = robot.find("joint[@name='fr3_exp020_sphere_center_joint']/origin")
    stem = robot.find("joint[@name='fr3_exp020_tool_stem_joint']/origin")
    cylinder = robot.find("link[@name='fr3_exp020_tool_stem']/collision/geometry/cylinder")
    ball = robot.find("link[@name='fr3_exp020_sphere_center']")
    table = world.find(".//model[@name='tracking_exp020_table']")
    top = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2])/2

    parts = []
    for joint in robot.findall("joint[@type='fixed']"):
        child = joint.find('child').get('link')
        if joint.find('parent').get('link') != 'fr3_link8' or not child.startswith('fr3_exp020_'):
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
    hardware.find('plugin').text = 'fr3_hmfc/Fic1Hardware'
    for key, value in {
        'robot_type': 'fr3', 'initial_normal_force': preload,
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
    contact = ET.SubElement(gazebo, 'plugin', filename=str(libdir / 'libfic1_contact.so'),
                            name='fr3_hmfc::Fic1Contact')
    midpoint = float(stem.get('xyz').split()[2])
    half_length = float(cylinder.get('length'))/2
    for key, value in {
        'model_urdf': bare_path, 'contact_enabled': 'true', 'output_file': output / 'contact.csv',
        'tool_tcp_z': sphere.get('xyz').split()[2], 'sphere_radius': radius, 'plane_z': top,
        'stem_start_z': midpoint-half_length, 'stem_end_z': midpoint+half_length,
        'stem_radius': cylinder.get('radius'),
        'friction_mu': friction_mu, 'tangent_disturbance_N': tangent_disturbance,
        **contact_parameters,
    }.items():
        ET.SubElement(contact, key).text = str(value)

    return {'plane_z_m': top, 'sphere_radius_m': radius, 'tool_mass_kg': mass}


def create_scene(*, output, gui, q_initial, step, controller_config, controllers,
                 analytic_contact=False, preload=0.0, friction_mu=0.0, tangent_disturbance=0.0,
                 contact_parameters=None, scene_config=None):
    """Return launch actions and model values derived from the shared scene."""
    if not 0 < float(step) <= 0.001:
        raise ValueError('physics_step must be in (0, 0.001] s')
    if not isinstance(q_initial, list) or len(q_initial) != 7 or any(
            type(q) not in (int, float) or not math.isfinite(q) for q in q_initial):
        raise ValueError('q_initial_rad must contain seven finite joint angles in radians')
    if not controllers:
        raise ValueError('controllers must name at least one controller to spawn')
    if not 0 <= preload <= 10:
        raise ValueError('preload must be in [0, 10] N')
    for name, value in [('preload', preload), ('friction_mu', friction_mu),
                        ('tangent_disturbance', tangent_disturbance)]:
        if not math.isfinite(value) or value < 0 or (value > 0 and not analytic_contact):
            raise ValueError(f'{name} must be nonnegative and requires analytic contact when nonzero')
    config = scene_config or Path(get_package_share_directory('fr3_hmfc')) / 'config'
    output.mkdir(parents=True, exist_ok=True)
    document = xacro.process_file(str(config / 'fr3_iac1_tracking_exp020.urdf.xacro'),
                                 mappings={'hand': 'false', 'connected_to': 'world',
                                           'include_self_collision_geometry': 'false'})
    robot = ET.fromstring(document.toxml())

    control = ET.SubElement(robot, 'ros2_control', name='TrackingExp020Gazebo', type='system')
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
    controller_yaml = output / CONTROLLER_FILE
    world_path = output / 'iac1_tracking_exp020.world.sdf'
    world = ET.parse(config / world_path.name)
    world.find('world/physics/max_step_size').text = step
    world.write(world_path, encoding='unicode')
    contact = {}
    if analytic_contact:
        if contact_parameters is None:
            scene = load_config('cartesian-iac1e2-exp020-regulation')['scene']
            contact_parameters = {key: scene[key] for key in ('stiffness', 'damping', 'tangent_stiffness')}
        contact = _configure_analytic_contact(robot, gazebo_config, hardware, world, output,
                                              preload, friction_mu, tangent_disturbance, contact_parameters)
    if controller_yaml.resolve() != controller_config.resolve():
        shutil.copyfile(controller_config, controller_yaml)
    ET.SubElement(plugin, 'parameters').text = str(controller_yaml)
    ET.SubElement(plugin, 'hold_joints').text = 'true'
    model = ET.tostring(robot, encoding='unicode')
    model_path = output / 'fr3_iac1_tracking_exp020.urdf'
    model_path.write_text(model)

    resources = [str(Path(get_package_share_directory('franka_description')).parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) + [str(world_path)],
        additional_env={'GZ_SIM_RESOURCE_PATH': os.pathsep.join(resources)}, output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', 'iac1_tracking_exp020', '-name', 'fr3_tracking_exp020',
                            '-file', str(model_path)], output='screen')
    broadcaster = Node(package='controller_manager', executable='spawner',
                       arguments=[*controllers, '--activate-as-group', '--controller-manager-timeout', '30'],
                       output='screen')

    def on_spawn_exit(event, _context):
        if event.returncode == 0:
            return [broadcaster]
        return [Shutdown(reason='Could not spawn the FR3 tracking exp020 model')]

    actions = [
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
    return actions, {**contact, 'physics_step_s': float(step)}


def _setup_template(context, config):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    initial_state = Path(arg('initial_state_file') or config / 'iac1_tracking_exp020_initial.json')
    actions, _ = create_scene(
        output=Path(arg('output_dir')).resolve(),
        gui=arg('gui') == 'true',
        q_initial=json.loads(initial_state.read_text())['q_initial_rad'],
        step=arg('physics_step'),
        controller_config=Path(arg('controller_config') or config / CONTROLLER_FILE),
        controllers=arg('controllers').split(),
        analytic_contact=arg('contact_backend') == 'analytic',
        preload=float(arg('preload')),
        friction_mu=float(arg('friction_mu')),
        tangent_disturbance=float(arg('tangent_disturbance')),
        scene_config=config,
    )
    return actions


def template_launch_description(scene_name=''):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config' / scene_name
    output = Path.cwd() / 'results' / (scene_name or 'fr3_exp020_template')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('output_dir', default_value=str(output)),
        DeclareLaunchArgument('physics_step', default_value='0.00005',
                              description='Gazebo physics step in seconds'),
        DeclareLaunchArgument('initial_state_file', default_value='',
                              description='JSON with seven q_initial_rad values, defaults to the scene pose'),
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
        OpaqueFunction(function=_setup_template, kwargs={'config': config}),
    ])
