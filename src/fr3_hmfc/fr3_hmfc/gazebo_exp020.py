"""Names used by the original exp020 Gazebo experiments."""
from fr3_hmfc.gazebo_scene import SceneNames

EXP020 = SceneNames(
    model='fr3_iac1_tracking_exp020',
    world='iac1_tracking_exp020',
    entity='fr3_tracking_exp020',
    hardware='TrackingExp020Gazebo',
    tool='fr3_exp020',
    table='tracking_exp020_table',
    bare_model='regulation_bare_model',
    contact_config='cartesian-iac1e2-exp020-regulation',
)
