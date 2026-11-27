"""Launch or include the exp020 Gazebo robot, tool, table, and ROS 2 interfaces."""

from fr3_hmfc.gazebo_exp020 import EXP020
from fr3_hmfc.gazebo_scene import template_launch_description


def generate_launch_description():
    return template_launch_description(EXP020, 'fr3_exp020_template')
