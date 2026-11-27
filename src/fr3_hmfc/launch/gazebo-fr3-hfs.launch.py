"""Launch or include the gazebo-fr3-hfs scene derived from exp020."""

from fr3_hmfc.gazebo_exp020 import template_launch_description


def generate_launch_description():
    return template_launch_description('gazebo-fr3-hfs')
