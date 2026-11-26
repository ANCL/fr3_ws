"""Launch the cartesian-iac1e2-sphere experiment."""
from fr3_hmfc.gazebo_contact import launch_description


def generate_launch_description():
    return launch_description('cartesian-iac1e2-sphere')
