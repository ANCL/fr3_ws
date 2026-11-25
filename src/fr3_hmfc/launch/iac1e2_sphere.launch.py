"""Seven-axis IAC1E2 with the reviewed rigid spherical tool."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value=str(Path.cwd() / 'results/iac1e2_fr3_20deg/gazebo')),
        DeclareLaunchArgument('physics_step', default_value='0.00005'),
        DeclareLaunchArgument('gui', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(
            get_package_share_directory('fr3_hmfc')) / 'launch/fic1_seven.launch.py')),
            launch_arguments={'spherical_tool': 'true', 'iac1': 'true', 'force_gain': '1',
                'output_dir': LaunchConfiguration('output_dir'),
                'physics_step': LaunchConfiguration('physics_step'), 'gui': LaunchConfiguration('gui')}.items())])
