"""Generate the FIC1 real-robot description and controller configuration."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-fic1-hardware')
