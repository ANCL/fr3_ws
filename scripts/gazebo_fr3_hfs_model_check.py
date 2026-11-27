#!/usr/bin/env python3
"""Check the default gazebo-fr3-hfs preview model."""
import numpy as np

from gazebo_scene_model_check import main
from sphere_tool_check import transform


def check_hand_tool(robot, frames, ball_radius):
    hand = robot.find("link[@name='fr3_hand']")
    assert hand.find('collision/geometry/mesh').get('filename').endswith(
        '/franka_hand_white/collision/hand.stl')
    mount = frames['fr3_hfs_tool_mount']
    hand_inverse = np.linalg.inv(frames['fr3_hand'])
    np.testing.assert_allclose((hand_inverse @ mount)[:3, 3], [0, 0, 0.066], atol=1e-12)
    mount_to_ball = (np.linalg.inv(mount) @ frames['fr3_hfs_sphere_center'])[:3, 3]
    np.testing.assert_allclose(mount_to_ball + [0, 0, ball_radius], [0, 0, 0.125], atol=1e-12)

    stem = robot.find("link[@name='fr3_hfs_tool_stem']/collision/geometry/cylinder")
    stem_z = (np.linalg.inv(mount) @ frames['fr3_hfs_tool_stem'])[2, 3]
    np.testing.assert_allclose(stem_z - float(stem.get('length'))/2, 0, atol=1e-12)
    gaps = {}
    for index, finger, sign in [(1, 'fr3_leftfinger', 1), (2, 'fr3_rightfinger', -1)]:
        assert robot.find(f"joint[@name='fr3_finger_joint{index}']").get('type') == 'fixed'
        finger_pose = hand_inverse @ frames[finger]
        np.testing.assert_allclose(finger_pose[:3, 3], [0, sign*0.012, 0.0584], atol=1e-12)
        link = robot.find(f"link[@name='{finger}']")
        distances = []
        for collision in link.findall('collision'):
            origin = collision.find('origin')
            pose = finger_pose @ transform(origin.get('xyz'), origin.get('rpy'))
            half_size = np.fromstring(collision.find('geometry/box').get('size'), sep=' ')/2
            distances.append(sign*pose[1, 3] - abs(pose[1, :3]) @ half_size)
        gaps[finger] = min(distances) - float(stem.get('radius'))
        assert gaps[finger] > 0
    return {'mount_to_sphere_tip_m': float(mount_to_ball[2] + ball_radius),
            'tool_stem_to_finger_lateral_clearance_m': gaps}


if __name__ == '__main__':
    main(model='fr3_hfs', world_name='fr3_hfs', tool='fr3_hfs',
         table_name='fr3_hfs_table', initial_file='gazebo-fr3-hfs/fr3_hfs_initial.json',
         ball_offset=0.1785, ball_radius=0.0125, table_height=0.21419166117814328,
         initial_gap=0.0001, software_ee_xz=(0.5580690636710935, 0.30180324942838077),
         check_tool=check_hand_tool)
