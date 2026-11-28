#!/usr/bin/env python3
"""Analyze matched HFS runs with held versus vertically tracking wrists."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from gazebo_fr3_hfs_cartesian_force_report import analyze, chart, JOINTS
from sphere_tool_check import transform


def shaft_tilt(urdf, positions):
    robot = ET.parse(urdf)
    rotation = np.eye(3)
    for name, q in zip(JOINTS, positions.T):
        joint = robot.find(f"./joint[@name='{name}']")
        np.testing.assert_allclose(np.fromstring(joint.find('axis').get('xyz'), sep=' '), [0, 0, 1])
        origin = transform(rpy=joint.find('origin').get('rpy'))[:3, :3]
        c, s = np.cos(q), np.sin(q)
        turn = np.zeros((len(q), 3, 3))
        turn[:, 0, 0] = turn[:, 1, 1] = c
        turn[:, 0, 1], turn[:, 1, 0], turn[:, 2, 2] = -s, s, 1
        rotation = rotation @ origin @ turn
    flange = robot.find("./joint[@name='fr3_joint8']/origin")
    shaft = (rotation @ transform(rpy=flange.get('rpy'))[:3, :3])[:, :, 2]
    return np.rad2deg(np.arctan2(np.linalg.norm(shaft[:, :2], axis=1), -shaft[:, 2]))


def load_run(run):
    analyze(run, run / 'figures')
    result = json.loads((run / 'validation.json').read_text())
    tracking = np.genfromtxt(run / 'force_tracking.csv', delimiter=',', names=True)
    joints = np.genfromtxt(run / 'joint_states.csv', delimiter=',', names=True)
    q = np.column_stack([joints[f'q{i}_rad'] for i in range(1, 8)])
    tilt = shaft_tilt(run / 'fr3_hfs.urdf', q)
    t = joints['time_s']
    force = tracking[tracking['phase'] == 2]
    assert len(force) and result['first_physical_contact_s'] is not None
    plateau = force[np.isclose(force['reference_N'], force['target_N'], atol=1e-9, rtol=0)]
    start = force['time_s'][0]
    stop = tracking['time_s'][np.flatnonzero(tracking['phase'] >= 3)[0]]
    in_force = (t >= start) & (t <= stop)
    during_run = (t >= 0) & (t <= stop)
    assert np.any(in_force)
    initial_index = np.argmin(np.abs(t))
    np.savetxt(run / 'wrist.csv', np.column_stack([t, tilt, q[:, 4:6]]), delimiter=',',
               header='time_s,shaft_tilt_deg,q5_rad,q6_rad', comments='')
    last_second = plateau[plateau['time_s'] > plateau['time_s'][-1] - 1] if len(plateau) else plateau
    result.update(
        shaft_initial_tilt_deg=float(tilt[initial_index]),
        shaft_max_tilt_until_stop_deg=float(np.max(tilt[during_run])),
        shaft_force_phase_max_tilt_deg=float(np.max(tilt[in_force])),
        shaft_force_phase_rms_tilt_deg=float(np.sqrt(np.mean(tilt[in_force] ** 2))),
        plateau_duration_s=float(np.ptp(plateau['time_s'])) if len(plateau) else 0.0,
        last_plateau_second_joint6_mean_effort_Nm=float(np.mean(last_second['u6_Nm']))
        if len(last_second) else None,
        peak_abs_ee_x_excursion_mm=float(1000 * np.max(np.abs(
            force['ee_x_m'] - tracking['ee_x_m'][0]))),
        peak_abs_ee_z_excursion_mm=float(1000 * np.max(np.abs(
            force['ee_z_m'] - tracking['ee_z_m'][0]))),
    )
    active = (tracking['time_s'] >= 0) & (tracking['time_s'] <= stop)
    contact_lines = (run / 'contact.csv').read_text().splitlines(keepends=True)
    if not contact_lines[-1].endswith('\n'):
        contact_lines.pop()
    contact = np.genfromtxt(contact_lines, delimiter=',', names=True)
    origin = tracking['bag_sim_time_s'][0] - tracking['time_s'][0]
    contact_time = contact['sim_time_s'] - origin
    contact_mask = (contact_time >= 0) & (contact_time <= stop)
    params = yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text())
    return (result, params, t[during_run], tilt[during_run], q[during_run, 4:6],
            tracking[active], contact_time[contact_mask], contact[contact_mask])


def compare(root, case):
    held = load_run(root / f'{case}-aligned-hold')
    vertical = load_run(root / f'{case}-vertical')
    controller = 'cartesian_force_controller'
    assert held[1][controller] == vertical[1][controller], 'The two trials must use the same parameters'
    assert vertical[1]['controller_manager']['ros__parameters'][controller]['type'].endswith(
        '/CartesianForceVerticalController')
    for result, *_ in (held, vertical):
        assert abs(result['initial_gap_mm'] - 0.1) < 0.01
        assert result['shaft_initial_tilt_deg'] < 0.05
        assert result['min_stem_clearance_until_stop_mm'] > 0
    output = root / f'{case}-comparison'
    output.mkdir(exist_ok=True)
    runs = [(held, '--', r'$\mathrm{Hold}$'), (vertical, '-', r'$\mathrm{Vertical}$')]
    chart(output, 'orientation', [
        (r'$\theta\;[{}^\circ]$', [(t, tilt, style, label)
         for (_, _, t, tilt, _, _, _, _), style, label in runs]),
        *[(rf'$q_{i+5}\;[\mathrm{{rad}}]$', [(t, q[:, i], style, None)
           for (_, _, t, _, q, _, _, _), style, _ in runs]) for i in range(2)],
    ])
    chart(output, 'position-velocity', [
        *[(rf'$\Delta {axis}_\mathrm{{EE}}\;[\mathrm{{mm}}]$', [
            (trace['time_s'], 1000 * (trace[f'ee_{axis}_m'] - trace[f'ee_{axis}_m'][0]), style, label)
            for (_, _, _, _, _, trace, _, _), style, label in runs]) for axis in 'xz'],
        *[(rf'$v_{{{axis},\mathrm{{ball}}}}\;[\mathrm{{mm/s}}]$', [
            (ct, 1000 * contact[f'v{axis}_mps'], style, None)
            for (_, _, _, _, _, _, ct, contact), style, _ in runs]) for axis in 'xz'],
    ])
    comparison = {'aligned_hold': held[0], 'vertical': vertical[0]}
    (output / 'comparison.json').write_text(json.dumps(comparison, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('case', choices=['default', 'run12'])
    args = parser.parse_args()
    compare(args.root, args.case)
