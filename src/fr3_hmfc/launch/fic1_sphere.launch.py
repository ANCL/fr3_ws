"""Compatibility entry for cartesian-fic1-sphere."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-fic1-sphere')
