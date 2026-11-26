"""Launch the FIC1 spherical-tool baseline with direct force feedback."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-fic1-sphere-force-feedback')
