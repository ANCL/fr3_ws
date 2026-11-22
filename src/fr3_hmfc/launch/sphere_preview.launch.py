"""Static Gazebo inspection of the FR3 fixed spherical tool, before contact experiments."""
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    package = Path(get_package_share_directory('fr3_hmfc'))
    output = Path(LaunchConfiguration('output_dir').perform(context)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    robot = ET.fromstring(xacro.process_file(str(package / 'config/fr3_sphere.urdf.xacro'),
        mappings={'hand': 'false', 'connected_to': '',
                  'include_self_collision_geometry': 'false'}).toxml())
    (output / 'sphere_robot.urdf').write_text(ET.tostring(robot, encoding='unicode'))
    config = json.loads((package / 'config/fic1_parameters.json').read_text())
    q0 = [0, config['q2_initial'], 0, config['q4_initial'], 0, math.pi/2, 0]
    # Bake joint angles into fixed transforms, leaving the reusable model movable.
    for i, angle in enumerate(q0, start=1):
        joint = robot.find(f"joint[@name='fr3_joint{i}']")
        assert joint.find('axis').get('xyz') == '0 0 1'
        child = joint.find('child').get('link')
        frozen = f'preview_joint{i}_origin'
        ET.SubElement(robot, 'link', name=frozen)
        joint.set('type', 'fixed')
        joint.find('child').set('link', frozen)
        for tag in ('axis', 'limit', 'safety_controller', 'dynamics'):
            for element in joint.findall(tag):
                joint.remove(element)
        rotation = ET.SubElement(robot, 'joint', name=f'preview_joint{i}_angle', type='fixed')
        ET.SubElement(rotation, 'parent', link=frozen)
        ET.SubElement(rotation, 'child', link=child)
        ET.SubElement(rotation, 'origin', rpy=f'0 0 {angle}')
    ET.SubElement(robot, 'link', name='world')
    anchor = ET.SubElement(robot, 'joint', name='preview_world_joint', type='fixed')
    ET.SubElement(anchor, 'parent', link='world')
    ET.SubElement(anchor, 'child', link='fr3_link0')
    ET.SubElement(ET.SubElement(robot, 'gazebo'), 'static').text = 'true'
    urdf = ET.tostring(robot, encoding='unicode')
    (output / 'sphere_preview.urdf').write_text(urdf)
    world = '''<sdf version="1.9"><world name="sphere_preview">
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
      <light name="sun" type="directional"><pose>0 0 3 0 0 0</pose>
        <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 -0.4 -1</direction></light>
      </world></sdf>'''
    world = ET.fromstring(world)
    view = ET.SubElement(world.find('world'), 'gui')
    scene = ET.SubElement(view, 'plugin', filename='MinimalScene', name='3D View')
    properties = ET.SubElement(scene, 'gz-gui')
    ET.SubElement(properties, 'property', type='bool', key='showTitleBar').text = 'false'
    ET.SubElement(properties, 'property', type='string', key='state').text = 'docked'
    for tag, value in {'engine': 'ogre2', 'scene': 'scene', 'ambient_light': '0.4 0.4 0.4',
                       'background_color': '0.85 0.85 0.85',
                       'camera_pose': '1.25 -1.25 0.85 0 0.28 2.22'}.items():
        ET.SubElement(scene, tag).text = value
    for name in ('GzSceneManager', 'InteractiveViewControl', 'EntityContextMenuPlugin'):
        properties = ET.SubElement(ET.SubElement(view, 'plugin', filename=name, name=name), 'gz-gui')
        for key, kind, value in [('state', 'string', 'floating'), ('showTitleBar', 'bool', 'false'),
                                  ('width', 'double', '5'), ('height', 'double', '5')]:
            ET.SubElement(properties, 'property', type=kind, key=key).text = value
    (output / 'sphere_preview.sdf').write_text(ET.tostring(world, encoding='unicode'))
    resources = os.path.dirname(get_package_share_directory('franka_description'))
    os.environ['GZ_SIM_RESOURCE_PATH'] = resources + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    return [
        ExecuteProcess(cmd=['gz', 'sim', '-r'] + ([] if gui else ['-s']) +
                       [str(output / 'sphere_preview.sdf')], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='ros_gz_sim', executable='create', arguments=[
            '-world', 'sphere_preview', '-name', 'fr3_sphere_preview',
            '-file', str(output / 'sphere_preview.urdf')], output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/sphere_preview')),
        OpaqueFunction(function=setup)])
