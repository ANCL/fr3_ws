#!/usr/bin/env python3
"""Verify the generated exp020 Gazebo model, frames and initial clearances."""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from sphere_tool_check import poses


def clearance(link, pose, table_z):
    geometry = link.find('collision/geometry')[0]
    vertical = pose[2, :3]
    if geometry.tag == 'box':
        half_size = np.fromstring(geometry.get('size'), sep=' ') / 2
        extent = np.abs(vertical) @ half_size
    elif geometry.tag == 'cylinder':
        extent = (np.linalg.norm(vertical[:2]) * float(geometry.get('radius')) +
                  abs(vertical[2]) * float(geometry.get('length')) / 2)
    else:
        assert geometry.tag == 'sphere'
        extent = float(geometry.get('radius'))
    return float(pose[2, 3] - extent - table_z)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='output_dir from iac1_tracking_exp020.launch.py')
    args = parser.parse_args()
    output = args.output
    robot_file = output / 'fr3_iac1_tracking_exp020.urdf'
    robot = ET.parse(robot_file).getroot()
    world = ET.parse(output / 'iac1_tracking_exp020.world.sdf').getroot()
    initial = json.loads((Path(__file__).resolve().parents[1] /
                          'src/fr3_hmfc/config/iac1_tracking_exp020_initial.json').read_text())
    names = [f'fr3_joint{i}' for i in range(1, 8)]
    assert [j.get('name') for j in robot.findall("joint[@type='revolute']")] == names
    control = robot.find('ros2_control')
    angles = {name: float(control.find(f"joint[@name='{name}']/state_interface"
                                       "[@name='position']/param[@name='initial_value']").text)
              for name in names}
    np.testing.assert_array_equal(list(angles.values()), initial['q_initial_rad'])
    frames = poses(robot, angles)
    flange = frames['fr3_link8']
    software_ee = frames['fr3_exp020_software_ee']
    ball = frames['fr3_exp020_sphere_center']
    for target, offset in [(software_ee, 0.1034), (ball, 0.2355)]:
        np.testing.assert_allclose((np.linalg.inv(flange) @ target)[:3, 3], [0, 0, offset],
                                   atol=1e-12)
    np.testing.assert_allclose(software_ee[[0, 2], 3], [0.5530245900154114, 0.3065281510353088],
                               atol=1e-6, rtol=0)

    table = world.find(".//model[@name='tracking_exp020_table']")
    assert table.findtext('static') == 'true'
    table_pose = np.fromstring(table.findtext('pose'), sep=' ')
    np.testing.assert_array_equal(table_pose[3:], [0, 0, 0])
    table_size = np.fromstring(table.findtext('link/collision/geometry/box/size'), sep=' ')
    np.testing.assert_array_equal(table_size, np.fromstring(table.findtext('link/visual/geometry/box/size'), sep=' '))
    table_z = table_pose[2] + table_size[2] / 2
    np.testing.assert_allclose(table_z, 0.165, atol=1e-12)
    assert np.all(np.abs(ball[:2, 3] - table_pose[:2]) < table_size[:2] / 2)
    assert world.findtext('world/physics/max_step_size') == '0.00005'

    gaps = {link.get('name'): clearance(link, frames[link.get('name')], table_z)
            for link in robot.findall('link') if link.get('name').startswith('fr3_exp020_')
            and link.find('collision') is not None}
    for name, value in gaps.items():
        assert value > 0, (name, value)
    gap = gaps['fr3_exp020_sphere_center']
    assert min(gaps.values()) == gap
    np.testing.assert_allclose(gap, 0.00213912, atol=1e-7, rtol=0)

    converted = subprocess.run(['gz', 'sdf', '-p', str(robot_file)],
                               capture_output=True, text=True, check=True)
    sdf = ET.fromstring(converted.stdout)
    assert len(sdf.findall(".//joint[@type='revolute']")) == 7
    for kind in ('visual', 'collision'):
        spheres = sdf.findall(f'.//{kind}/geometry/sphere/radius')
        assert len(spheres) == 1 and float(spheres[0].text) == 0.0075
    (output / 'fr3_iac1_tracking_exp020_converted.sdf').write_text(converted.stdout)
    report = {
        'passed': True,
        'table_z_m': table_z,
        'q_initial_rad': angles,
        'software_ee_m': software_ee[:3, 3].tolist(),
        'sphere_center_m': ball[:3, 3].tolist(),
        'sphere_radius_m': 0.0075,
        'tool_clearance_m': gaps,
    }
    (output / 'model_validation.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
