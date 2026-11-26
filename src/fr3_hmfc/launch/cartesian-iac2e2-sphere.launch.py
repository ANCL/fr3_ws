"""Launch the spherical-tool intrinsic iac2e2 experiment."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-iac2e2-sphere')
