#!/usr/bin/env python3
"""Validate the actual Gazebo run against the separately integrated MATLAB ODE."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def load(path):
    data = np.genfromtxt(path, delimiter=',', names=True)
    assert data.size > 100, f'Insufficient data: {path}'
    assert all(np.isfinite(data[n]).all() for n in data.dtype.names), f'Nonfinite data: {path}'
    return data


def compare(reference, run):
    ode = load(reference / 'fic1_ode.csv')
    control = load(run / 'fic1_controller.csv')
    contact = load(run / 'fic1_contact.csv')
    t = control['time_s']
    assert t[0] == 0 and t[-1] >= 36 and np.all(np.diff(t) > 0)
    absolute = control['sim_time_s']
    assert contact['sim_time_s'][0] <= absolute[0]
    assert contact['sim_time_s'][-1] >= absolute[-1], 'Contact log ends before controller log'
    force = np.interp(absolute, contact['sim_time_s'], contact['force_N'])
    diffs = {name: control[name] - np.interp(t, ode['time_s'], ode[name]) for name in
             ('px_m', 'pz_m', 'vx_mps', 'vz_mps', 'q2_rad', 'q4_rad',
              'dq2_radps', 'dq4_radps', 'tau2_Nm', 'tau4_Nm')}
    max_pair = lambda a, b: float(np.max(np.hypot(diffs[a], diffs[b])))
    mask = t >= 0.05
    geometry_error = max(float(np.max(np.abs(control[name] - np.interp(
        absolute, contact['sim_time_s'], contact[name])))) for name in ('px_m', 'pz_m'))
    bounds = ET.parse(run / 'fic1_model.urdf')
    in_limits = True
    for i in (2, 4):
        limit = bounds.find(f"joint[@name='joint{i}']/limit")
        in_limits &= bool(np.all(control[f'q{i}_rad'] > float(limit.get('lower'))) and
                          np.all(control[f'q{i}_rad'] < float(limit.get('upper'))))
    report = {
        'samples': int(t.size), 'duration_s': float(t[-1]),
        'physics_step_s': json.loads((run / 'fic1_run_config.json').read_text())['physics_step'],
        'controller_period_min_s': float(np.min(np.diff(absolute))),
        'controller_period_median_s': float(np.median(np.diff(absolute))),
        'controller_period_max_s': float(np.max(np.diff(absolute))),
        'position_max_difference_m': max_pair('px_m', 'pz_m'),
        'velocity_max_difference_mps': max_pair('vx_mps', 'vz_mps'),
        'joint_position_max_difference_rad': max_pair('q2_rad', 'q4_rad'),
        'joint_velocity_max_difference_radps': max_pair('dq2_radps', 'dq4_radps'),
        'torque_max_difference_Nm': max_pair('tau2_Nm', 'tau4_Nm'),
        'force_max_difference_N': float(np.max(np.abs(force - 10))),
        'force_after_50ms_max_difference_N': float(np.max(np.abs(force[mask] - 10))),
        'force_min_N': float(np.min(force)), 'force_final_N': float(force[-1]),
        'max_penetration_m': float(np.max(0.2 - control['pz_m'])),
        'final_tangential_error_m': float(0.75 - control['px_m'][-1]),
        'max_joint_speed_radps': max(float(np.max(np.abs(control[f'dq{i}_radps']))) for i in (2, 4)),
        'max_joint_acceleration_radps2': max(float(np.max(np.abs(np.diff(control[f'dq{i}_radps']) / np.diff(t)))) for i in (2, 4)),
        'max_joint_torque_Nm': max(float(np.max(np.abs(control[f'tau{i}_Nm']))) for i in (2, 4)),
        'physics_vs_model_position_max_m': geometry_error,
        'joint_position_limits_passed': in_limits,
        'thresholds': {'position_m': 0.001, 'velocity_mps': 0.005, 'force_after_50ms_N': 0.5},
    }
    raw = (contact['sim_time_s'] >= absolute[0]) & (contact['sim_time_s'] <= absolute[-1])
    report['raw_contact_force_min_N'] = float(np.min(contact['force_N'][raw]))
    if 'force_min_N' in contact.dtype.names:
        report['raw_contact_force_min_N'] = float(np.min(contact['force_min_N'][raw]))
        report['raw_contact_force_max_N'] = float(np.max(contact['force_max_N'][raw]))
        settled = raw & (contact['sim_time_s'] >= absolute[0] + 0.05)
        report['force_after_50ms_max_difference_N'] = max(
            float(np.max(np.abs(contact['force_min_N'][settled] - 10))),
            float(np.max(np.abs(contact['force_max_N'][settled] - 10))))
        report['zero_effort_steps_during_run'] = int(
            np.max(contact['zero_effort_steps'][raw]) - np.min(contact['zero_effort_steps'][raw]))
    report['passed'] = bool(report['position_max_difference_m'] < 0.001 and
        report['velocity_max_difference_mps'] < 0.005 and
        report['force_after_50ms_max_difference_N'] < 0.5 and
        report['raw_contact_force_min_N'] > 0 and in_limits and
        report['max_joint_speed_radps'] < 2.62 and report['max_joint_torque_Nm'] < 87 and
        geometry_error < 5e-5)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, default=Path('results/fic1_fr3_20deg/reference'))
    parser.add_argument('--run', type=Path, default=Path('results/fic1_fr3_20deg/gazebo'))
    args = parser.parse_args()
    report = compare(args.reference, args.run)
    (args.run / 'fic1_validation.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    assert report['passed'], 'FIC1 ODE comparison failed; see validation report'


if __name__ == '__main__':
    main()
