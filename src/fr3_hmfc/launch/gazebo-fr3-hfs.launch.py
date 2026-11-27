"""Launch or include the gazebo-fr3-hfs scene."""

from fr3_hmfc.gazebo_scene import SceneNames, template_launch_description

HFS = SceneNames(
    model='fr3_hfs',
    world='fr3_hfs',
    entity='fr3_hfs_robot',
    hardware='Fr3HfsGazebo',
    tool='fr3_hfs',
    table='fr3_hfs_table',
    bare_model='fr3_hfs_bare_model',
    contact_config='gazebo-fr3-hfs/fr3_hfs_contact',
    finger_extension=0.012,
    analytic_hardware_plugin='fr3_hmfc/HfsHardware',
)


def generate_launch_description():
    return template_launch_description(HFS, 'gazebo-fr3-hfs', config_subdir='gazebo-fr3-hfs')
