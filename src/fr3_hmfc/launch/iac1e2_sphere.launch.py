"""Seven-axis IAC1E2 with the reviewed rigid spherical tool."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('physics_step', default_value='0.00005'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('initial_angle_deg', default_value='-20'),
        DeclareLaunchArgument('stationary_reference', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(
            get_package_share_directory('fr3_hmfc')) / 'launch/fic1_seven.launch.py')),
            launch_arguments={'spherical_tool': 'true', 'iac1': 'true', 'force_gain': '1',
                'initial_angle_deg': LaunchConfiguration('initial_angle_deg'),
                'stationary_reference': LaunchConfiguration('stationary_reference'),
                'output_dir': LaunchConfiguration('output_dir'),
                'physics_step': LaunchConfiguration('physics_step'), 'gui': LaunchConfiguration('gui')}.items())])
