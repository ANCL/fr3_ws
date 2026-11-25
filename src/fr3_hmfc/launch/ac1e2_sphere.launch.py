"""Seven-axis AC1E2 with the preloaded spherical tool."""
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
        DeclareLaunchArgument('initial_angle_deg', default_value='0'),
        DeclareLaunchArgument('ac1e2_gain', default_value='5.5151569595933072'),
        DeclareLaunchArgument('stationary_reference', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(
            get_package_share_directory('fr3_hmfc')) / 'launch/fic1_seven.launch.py')),
            launch_arguments={'spherical_tool': 'true', 'force_gain': '1', **{
                name: LaunchConfiguration(name) for name in ('initial_angle_deg', 'ac1e2_gain',
                    'stationary_reference', 'output_dir', 'physics_step', 'gui')}}.items())])
