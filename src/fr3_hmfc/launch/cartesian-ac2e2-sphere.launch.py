"""Launch the spherical-tool intrinsic ac2e2 experiment."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-ac2e2-sphere')
