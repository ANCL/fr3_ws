"""Compatibility entry for cartesian-fic2a3-sphere."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-fic2a3-sphere')
