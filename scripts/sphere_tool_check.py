#!/usr/bin/env python3
"""Check the generated tool model, frozen pose and Gazebo URDF conversion."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory


def transform(xyz='0 0 0', rpy='0 0 0'):
    r, p, y = np.fromstring(rpy, sep=' ')
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    t = np.eye(4)
    t[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = np.fromstring(xyz, sep=' ')
    return t


def poses(robot, angles):
    result = {'world': np.eye(4), 'fr3_link0': np.eye(4)}
    remaining = list(robot.findall('joint'))
    while remaining:
        ready = [joint for joint in remaining if joint.find('parent').get('link') in result]
        assert ready, 'Disconnected joint tree'
        for joint in ready:
            origin = joint.find('origin')
            t = transform(**{key: origin.get(key, '0 0 0') for key in ('xyz', 'rpy')}) if origin is not None else np.eye(4)
            t = t @ transform(rpy=f"0 0 {angles.get(joint.get('name'), 0)}")
            result[joint.find('child').get('link')] = result[joint.find('parent').get('link')] @ t
            remaining.remove(joint)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview', type=Path, required=True)
    args = parser.parse_args()
    robot = ET.parse(args.preview / 'sphere_robot.urdf').getroot()
    frozen = ET.parse(args.preview / 'sphere_preview.urdf').getroot()
    config = json.loads((Path(__file__).resolve().parents[1] / 'src/fr3_hmfc/config/fic1_parameters.json').read_text())
    q0 = [0, config['q2_initial'], 0, config['q4_initial'], 0, np.pi/2, 0]
    assert len(robot.findall("joint[@type='revolute']")) == 7
    assert all(joint.get('type') == 'fixed' for joint in frozen.findall('joint'))
    mount = robot.find("joint[@name='fr3_tool_mount']")
    assert mount.get('type') == 'fixed' and mount.find('parent').get('link') == 'fr3_link8'
    ball_joint = robot.find("joint[@name='fr3_tool_ball_joint']")
    assert ball_joint.get('type') == 'fixed'
    assert ball_joint.find('parent').get('link') == 'fr3_tool_stem'
    assert ball_joint.find('child').get('link') == 'fr3_tool_ball'
    np.testing.assert_allclose(np.fromstring(ball_joint.find('origin').get('xyz'), sep=' '), [0, 0, 0.08])
    for name, mass, diagonal in [('fr3_tool_ball', 0.1, [1.6e-5]*3),
                                ('fr3_tool_stem', 0.05, [0.05*(3*0.008**2+0.07**2)/12]*2+[1.6e-6])]:
        link = robot.find(f"link[@name='{name}']")
        assert float(link.find('inertial/mass').get('value')) == mass
        inertia = link.find('inertial/inertia')
        np.testing.assert_allclose([float(inertia.get(key)) for key in ('ixx', 'iyy', 'izz')], diagonal)
        assert all(float(inertia.get(key)) == 0 for key in ('ixy', 'ixz', 'iyz'))
        assert ET.tostring(link.find('visual/geometry')) == ET.tostring(link.find('collision/geometry'))
    dynamic_poses = poses(robot, {f'fr3_joint{i}': angle for i, angle in enumerate(q0, 1)})
    static_poses = poses(frozen, {})
    for name in dynamic_poses:
        np.testing.assert_allclose(static_poses[name], dynamic_poses[name], atol=1e-12)
    # Check official distal collision meshes against the ball's horizontal tangent plane.
    description = Path(get_package_share_directory('franka_description'))
    plane_z = dynamic_poses['fr3_tool_ball'][2, 3]-0.02
    clearances = {}
    for i in range(4, 8):
        mesh = (description / f'meshes/robots/fr3/collision/link{i}.stl').read_bytes()
        count = int.from_bytes(mesh[80:84], 'little')
        assert len(mesh) == 84+50*count, 'Expected the pinned binary STL format'
        vertices = np.ndarray((count, 3, 3), dtype='<f4', buffer=mesh, offset=96,
                              strides=(50, 12, 4)).reshape(-1, 3)
        pose = dynamic_poses[f'fr3_link{i}']
        clearances[f'fr3_link{i}'] = float((vertices @ pose[:3, :3].T+pose[:3, 3])[:, 2].min()-plane_z)
    assert min(clearances.values()) > 0.01, 'Distal robot geometry needs more tool clearance'
    for filename in ('sphere_robot', 'sphere_preview'):
        converted = subprocess.run(['gz', 'sdf', '-p', str(args.preview / f'{filename}.urdf')],
                                   text=True, capture_output=True, check=True)
        (args.preview / f'{filename}_converted.sdf').write_text(converted.stdout)
        sdf = ET.fromstring(converted.stdout)
        assert len(sdf.findall('.//visual/geometry/sphere')) == 1
        assert len(sdf.findall('.//collision/geometry/sphere')) == 1
        assert float(sdf.find('.//collision/geometry/sphere/radius').text) == 0.02
        if filename == 'sphere_robot':
            assert len(sdf.findall(".//joint[@type='revolute']")) == 7
            distal = sdf.find(".//link[@name='fr3_link7']/inertial/mass")
            base_mass = float(robot.find("link[@name='fr3_link7']/inertial/mass").get('value'))
            np.testing.assert_allclose(float(distal.text), base_mass+0.15, atol=1e-12)
        else:
            assert sdf.find('.//model/static').text == 'true'
    report = {'passed': True, 'movable_joints': 7, 'tool_mass_kg': 0.15,
              'ball_radius_m': 0.02, 'flange_to_ball_m': 0.08,
              'ball_center_world_m': dynamic_poses['fr3_tool_ball'][:3, 3].tolist(),
              'initial_distal_clearance_m': clearances,
              'checks': ['fixed flange mounting', 'analytic inertias', 'visual/collision geometry',
                         'all link poses preserved by freezing', 'initial distal collision mesh clearance',
                         'Gazebo SDF geometry and lumped payload']}
    (args.preview / 'sphere_validation.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
