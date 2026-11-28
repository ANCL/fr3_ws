"""Assemble and launch FR3 Gazebo contact scenes."""
from dataclasses import dataclass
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


@dataclass(frozen=True)
class SceneNames:
    model: str
    world: str
    entity: str
    hardware: str
    tool: str
    table: str
    bare_model: str
    contact_config: str
    finger_extension: float | None = None
    analytic_hardware_plugin: str = 'fr3_hmfc/Fic1Hardware'


def _origin_transform(element):
    origin = element.find('origin')
    if origin is None:
        return np.eye(3), np.zeros(3)
    xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    angles = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
    cr, cp, cy = np.cos(angles)
    sr, sp, sy = np.sin(angles)
    rotation = np.array([
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ])
    return rotation, xyz


def _fix_fingers(robot, extension):
    for name in ('fr3_finger_joint1', 'fr3_finger_joint2'):
        joint = robot.find(f"joint[@name='{name}']")
        rotation, xyz = _origin_transform(joint)
        axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
        xyz += extension * (rotation @ axis)
        joint.find('origin').set('xyz', ' '.join(map(str, xyz)))
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'mimic', 'dynamics'):
            element = joint.find(tag)
            if element is not None:
                joint.remove(element)


def _fixed_tool_inertia(robot, frames):
    parts = []
    for name, (rotation, xyz) in frames.items():
        if name == 'fr3_link8':
            continue
        inertial = robot.find(f"link[@name='{name}']/inertial")
        if inertial is None:
            continue
        orientation, offset = _origin_transform(inertial)
        axes = rotation @ orientation
        inertia = inertial.find('inertia')
        ixx, ixy, ixz, iyy, iyz, izz = (
            float(inertia.get(key)) for key in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'))
        tensor = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]
        parts.append((float(inertial.find('mass').get('value')),
                      xyz + rotation @ offset, axes @ tensor @ axes.T))
    mass = sum(m for m, _, _ in parts)
    center = sum(m*r for m, r, _ in parts)/mass
    tensor = np.zeros((3, 3))
    for m, r, inertia in parts:
        delta = r-center
        tensor += inertia + m*(np.dot(delta, delta)*np.eye(3)-np.outer(delta, delta))
    return mass, center, tensor


def _configure_analytic_contact(scene, robot, gazebo, hardware, world, output,
                                preload, friction_mu, tangent_disturbance, contact_parameters):
    ee_z = robot.find(f"joint[@name='{scene.tool}_software_ee_joint']/origin").get('xyz').split()[2]
    cylinder = robot.find(f"link[@name='{scene.tool}_tool_stem']/collision/geometry/cylinder")
    ball = robot.find(f"link[@name='{scene.tool}_sphere_center']")
    table = world.find(f".//model[@name='{scene.table}']")
    top = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2])/2

    fixed_children = {}
    for joint in robot.findall("joint[@type='fixed']"):
        fixed_children.setdefault(joint.find('parent').get('link'), []).append(joint)
    frames = {'fr3_link8': (np.eye(3), np.zeros(3))}
    descendants = ['fr3_link8']
    while descendants:
        parent = descendants.pop()
        rotation, xyz = frames[parent]
        for joint in fixed_children.get(parent, ()):
            child = joint.find('child').get('link')
            orientation, offset = _origin_transform(joint)
            frames[child] = (rotation @ orientation, xyz + rotation @ offset)
            descendants.append(child)
    mass, center, tensor = _fixed_tool_inertia(robot, frames)
    hardware.find('plugin').text = scene.analytic_hardware_plugin
    for key, value in {
        'robot_type': 'fr3', 'initial_normal_force': preload,
        'seed_force_from_preload': 'true', 'tool_tcp_z': ee_z,
        'tool_mass': mass, 'tool_com_z': center[2], 'tool_ixx': tensor[0, 0],
        'tool_iyy': tensor[1, 1], 'tool_izz': tensor[2, 2],
        'tool_com_x': center[0], 'tool_com_y': center[1],
        'tool_ixy': tensor[0, 1], 'tool_ixz': tensor[0, 2], 'tool_iyz': tensor[1, 2],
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
    bare_path = output / f'{scene.bare_model}.urdf'
    bare_path.write_text(bare.toxml())
    libdir = Path(get_package_prefix('fr3_hmfc')) / 'lib'
    contact = ET.SubElement(gazebo, 'plugin', filename=str(libdir / 'libfic1_contact.so'),
                            name='fr3_hmfc::Fic1Contact')
    midpoint = frames[f'{scene.tool}_tool_stem'][1][2]
    half_length = float(cylinder.get('length'))/2
    for key, value in {
        'model_urdf': bare_path, 'contact_enabled': 'true', 'output_file': output / 'contact.csv',
        'tool_tcp_z': frames[f'{scene.tool}_sphere_center'][1][2],
        'sphere_radius': radius, 'plane_z': top,
        'stem_start_z': midpoint-half_length, 'stem_end_z': midpoint+half_length,
        'stem_radius': cylinder.get('radius'),
        'friction_mu': friction_mu, 'tangent_disturbance_N': tangent_disturbance,
        **contact_parameters,
    }.items():
        ET.SubElement(contact, key).text = str(value)

    return {'plane_z_m': top, 'sphere_radius_m': radius, 'tool_mass_kg': mass}


def create_scene(*, scene, config, output, gui, q_initial, step, controller_config, controllers,
                 analytic_contact=False, preload=0.0, friction_mu=0.0, tangent_disturbance=0.0,
                 contact_parameters=None, table_height_m=None, force_error_profile=''):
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
    if force_error_profile:
        if not analytic_contact or scene.analytic_hardware_plugin != 'fr3_hmfc/HfsHardware':
            raise ValueError('force_error_profile requires the HFS analytic scene')
        force_error_profile = Path(force_error_profile).resolve(strict=True)
        if not force_error_profile.is_file():
            raise ValueError('force_error_profile must be a file')
    for name, value in [('preload', preload), ('friction_mu', friction_mu),
                        ('tangent_disturbance', tangent_disturbance)]:
        if not math.isfinite(value) or value < 0 or (value > 0 and not analytic_contact):
            raise ValueError(f'{name} must be nonnegative and requires analytic contact when nonzero')
    output.mkdir(parents=True, exist_ok=True)
    document = xacro.process_file(str(config / f'{scene.model}.urdf.xacro'),
                                 mappings={'hand': str(scene.finger_extension is not None).lower(),
                                           'connected_to': 'world',
                                           'include_self_collision_geometry': 'false'})
    robot = ET.fromstring(document.toxml())
    if scene.finger_extension is not None:
        _fix_fingers(robot, scene.finger_extension)

    control = ET.SubElement(robot, 'ros2_control', name=scene.hardware, type='system')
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
    controller_yaml = output / f'{scene.world}_controllers.yaml'
    world_path = output / f'{scene.world}.world.sdf'
    world = ET.parse(config / world_path.name)
    world.find('world/physics/max_step_size').text = step
    if table_height_m is not None:
        if not isinstance(table_height_m, (int, float)) or not math.isfinite(table_height_m):
            raise ValueError('table_height_m must be finite')
        table = world.find(f".//model[@name='{scene.table}']")
        pose = table.find('pose')
        thickness = float(table.findtext('link/collision/geometry/box/size').split()[2])
        xyz_rpy = pose.text.split()
        xyz_rpy[2] = str(table_height_m - thickness / 2)
        pose.text = ' '.join(xyz_rpy)
    world.write(world_path, encoding='unicode')
    contact = {}
    if analytic_contact:
        if contact_parameters is None:
            parameters = load_config(scene.contact_config)['scene']
            contact_parameters = {key: parameters[key] for key in ('stiffness', 'damping', 'tangent_stiffness')}
        contact = _configure_analytic_contact(scene, robot, gazebo_config, hardware, world, output,
                                              preload, friction_mu, tangent_disturbance, contact_parameters)
        if force_error_profile:
            ET.SubElement(hardware, 'param', name='force_error_profile').text = str(force_error_profile)
    if controller_yaml.resolve() != controller_config.resolve():
        shutil.copyfile(controller_config, controller_yaml)
    ET.SubElement(plugin, 'parameters').text = str(controller_yaml)
    ET.SubElement(plugin, 'hold_joints').text = 'true'
    model = ET.tostring(robot, encoding='unicode')
    model_path = output / f'{scene.model}.urdf'
    model_path.write_text(model)

    resources = [str(Path(get_package_share_directory('franka_description')).parent)]
    if os.environ.get('GZ_SIM_RESOURCE_PATH'):
        resources.append(os.environ['GZ_SIM_RESOURCE_PATH'])
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) + [str(world_path)],
        additional_env={'GZ_SIM_RESOURCE_PATH': os.pathsep.join(resources)}, output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-world', scene.world, '-name', scene.entity,
                            '-file', str(model_path)], output='screen')
    broadcaster = Node(package='controller_manager', executable='spawner',
                       arguments=[*controllers, '--activate-as-group', '--controller-manager-timeout', '30'],
                       output='screen')

    def on_spawn_exit(event, _context):
        if event.returncode == 0:
            return [broadcaster]
        return [Shutdown(reason=f'Could not spawn the {scene.entity} model')]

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


def _setup_template(context, scene, config):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    initial_state = Path(arg('initial_state_file') or config / f'{scene.world}_initial.json')
    initial = json.loads(initial_state.read_text())
    actions, _ = create_scene(
        scene=scene,
        config=config,
        output=Path(arg('output_dir')).resolve(),
        gui=arg('gui') == 'true',
        q_initial=initial['q_initial_rad'],
        table_height_m=initial.get('table_height_m'),
        step=arg('physics_step'),
        controller_config=Path(arg('controller_config') or config / f'{scene.world}_controllers.yaml'),
        controllers=arg('controllers').split(),
        analytic_contact=arg('contact_backend') == 'analytic',
        preload=float(arg('preload')),
        friction_mu=float(arg('friction_mu')),
        tangent_disturbance=float(arg('tangent_disturbance')),
        force_error_profile=context.launch_configurations.get('force_error_profile', ''),
    )
    return actions


def template_launch_description(scene, output_name, config_subdir=''):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config' / config_subdir
    output = Path.cwd() / 'results' / output_name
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
        *([DeclareLaunchArgument('force_error_profile', default_value='',
                                 description='HFS controller force error, time in seconds and error in N')]
          if scene.analytic_hardware_plugin == 'fr3_hmfc/HfsHardware' else []),
        OpaqueFunction(function=_setup_template, kwargs={'scene': scene, 'config': config}),
    ])
