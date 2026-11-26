"""Launch the spherical-tool intrinsic fic2 experiment."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-fic2-sphere')
