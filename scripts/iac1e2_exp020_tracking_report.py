#!/usr/bin/env python3
"""Verify the shared IAC1E2 controller in exp020 and plot the recorded response."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def read_csv(path):
    return np.atleast_1d(np.genfromtxt(path, names=True, delimiter=','))


def peak(values):
    return float(np.max(np.abs(values)))


def check(run):
    assert (run / 'tracking_complete.txt').is_file(), f'{run} lacks confirmed controller deactivation'
    trial = json.loads((run / 'tracking_config.json').read_text())
    config = (run / 'tracking.conf').read_bytes()
    assert hashlib.sha256(config).hexdigest() == trial['tracking_config_sha256']
    settings = dict(content.split() for line in config.decode().splitlines()
                    if (content := line.partition('#')[0].strip()))
    data = read_csv(run / 'tracking.csv')
    contact = read_csv(run / 'contact.csv')
    t, dt, stamp = (data[name] for name in ('elapsed_s', 'period_s', 'sim_time_s'))
    contact_time = contact['sim_time_s']
    assert np.all(np.diff(contact_time) > 0) and contact_time[0] <= stamp[0] <= stamp[-1] <= contact_time[-1]
    confirmed = data['contact_confirmed'] == 1
    assert np.any(confirmed), f'{run} never confirmed contact'
    first = np.flatnonzero(confirmed)[0]
    tail = t >= t[-1] - 2
    window = (contact_time >= stamp[0]) & (contact_time <= stamp[-1])
    in_contact = window & (contact_time >= stamp[first])
    truth = np.interp(stamp, contact_time, contact['force_N'])
    p = np.column_stack([data['x_m'], data['z_m']])
    ref = np.column_stack([data['x_ref_m'], data['z_ref_m']])
    error = np.linalg.norm(p - ref, axis=1)
    position = np.column_stack([data[f'q_rad_{axis}'] for axis in range(1, 8)])
    speed = np.column_stack([data[f'dq_rad_s_{axis}'] for axis in range(1, 8)])
    effort = np.column_stack([data[f'tau_command_Nm_{axis}'] for axis in range(1, 8)])
    previous = np.column_stack([data[f'tau_previous_Nm_{axis}'] for axis in range(1, 8)])
    raw = np.column_stack([data[f'tau_raw_Nm_{axis}'] for axis in range(1, 8)])
    effort_limit = np.array([float(settings[f'torque_limit_{axis}_Nm']) for axis in range(1, 8)])
    model = ET.parse(run / 'fr3_iac1_tracking_exp020.urdf').getroot()
    limits = [model.find(f"joint[@name='fr3_joint{axis}']/limit") for axis in range(1, 8)]
    speed_limit = np.array([float(limit.get('velocity')) for limit in limits])
    q_min = [float(limit.get('lower')) for limit in limits]
    q_max = [float(limit.get('upper')) for limit in limits]
    for axis in (2, 4):
        q_min[axis - 1] = float(settings[f'joint_{axis}_min_rad'])
        q_max[axis - 1] = float(settings[f'joint_{axis}_max_rad'])
    excursion = np.max(np.abs(position - position[0]), axis=0)
    excursion_limit = np.array([float(settings['active_excursion_rad' if axis in (2, 4)
                                             else 'held_excursion_rad']) for axis in range(1, 8)])
    target = trial['force_target_N']
    final_true_error = peak(truth[tail] - target)
    final_estimate_error = peak(data['normal_force_N'][tail] - target)
    rate_budget = float(settings['torque_rate_Nm_s']) * np.minimum(dt, 0.001)
    force_min = float(np.min(contact['force_min_N'][in_contact]))
    gap = float(np.interp(stamp[0], contact_time, contact['contact_z_m']) - trial['plane_z_m'])
    measured_phase = window & (contact['force_N'] >= float(settings['contact_threshold_N']))
    report = dict(
        physics_step_s=trial['physics_step_s'], control_samples=len(t), contact_time_s=float(t[first]),
        contact_duration_s=float(t[-1] - t[first]), initial_gap_m=gap,
        peak_true_force_N=float(np.max(contact['force_max_N'][window])), minimum_confirmed_force_N=force_min,
        tail_true_force_error_N=final_true_error, tail_estimate_error_N=final_estimate_error,
        peak_position_error_m=float(np.max(error[confirmed])), final_position_error_m=float(error[-1]),
        peak_angle_deg=float(np.rad2deg(peak(data['effective_angle_rad']))),
        minimum_singular_value=float(np.min(data['min_xz_singular_value'])),
        max_joint_excursion_rad=excursion.tolist(), max_joint_speed_rad_s=np.max(np.abs(speed), axis=0).tolist(),
        max_torque_Nm=np.max(np.abs(effort), axis=0).tolist(),
        limited_samples=int(np.sum(data['limited'])), active_limited_samples=int(np.sum(data['active_limited'])),
        config_sha256=trial['tracking_config_sha256'], force_target_N=target,
        offset_m=[trial['dx_m'], trial['dz_m']],
        contact_model={name: trial[name] for name in ('stiffness', 'damping', 'tangent_stiffness')})
    checks = {
        'samples': bool(len(t) > 1000 and t[0] == dt[0] == 0 and np.all((dt[1:] > 0) & (dt[1:] <= 0.0021))
                        and np.allclose(dt[1:], np.diff(stamp), rtol=0, atol=1e-12)
                        and np.all(np.isfinite(data.view((float, len(data.dtype.names)))))),
        'contact': bool(first > 0 and np.all(confirmed[first:]) and force_min > 0
                        and t[-1]-t[first] >= float(settings['run_duration_s']) - 1e-9 and gap > 0
                        and np.any(measured_phase) and truth[0] == 0 and data['external_fz_N'][first] > 0),
        'force': bool(final_true_error <= 0.5 and final_estimate_error <= 0.5
                      and report['peak_true_force_N'] <= float(settings['max_measured_force_N'])),
        'tracking': bool(report['peak_position_error_m'] <= 0.001
                         and np.allclose(ref[-1] - ref[first], [trial['dx_m'], trial['dz_m']], rtol=0, atol=1e-9)),
        'limits': bool(np.all((position > q_min) & (position < q_max)) and np.all(excursion < excursion_limit)
                       and np.all(np.abs(speed) < speed_limit) and np.all(np.abs(effort) <= effort_limit + 1e-9)
                       and np.all(np.abs(effort - previous) <= rate_budget[:, None] + 1e-9)
                       and np.allclose(effort[:-1], previous[1:], rtol=0, atol=1e-12)
                       and np.array_equal(np.any(effort != raw, axis=1), data['limited'] == 1)
                       and np.array_equal(np.any(effort[:, [1, 3]] != raw[:, [1, 3]], axis=1),
                                          data['active_limited'] == 1)),
        'angle_and_geometry': bool(peak(data['effective_angle_rad'] - float(settings['nominal_angle_rad']))
                                   <= float(settings['max_angle_offset_rad'])
                                   and report['minimum_singular_value'] >= float(settings['min_xz_singular_value_m_rad'])
                                   and np.min(contact['stem_clearance_min_m'][window]) > 0),
    }
    report.update(checks=checks, passed=all(checks.values()))
    (run / 'tracking_validation.json').write_text(json.dumps(report, indent=2) + '\n')
    return report, data, truth


def plot(run, data, truth):
    t = data['elapsed_s']
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})

    def figure(name, panels):
        fig, axes = plt.subplots(len(panels), 1, sharex=True,
                                 figsize=(3.5, 1.4 * len(panels)), layout='constrained')
        for ax, (label, curves) in zip(np.atleast_1d(axes), panels):
            for legend, values in curves:
                ax.plot(t, values, label=legend, linewidth=0.8)
            ax.set_ylabel(label)
            ax.legend(loc='best', ncol=min(4, len(curves)))
        axes[-1].set_xlabel(r'$t\;[\mathrm{s}]$')
        fig.savefig(run / f'{name}.pdf')
        plt.close(fig)

    figure('position_velocity', [
        (r'$p\;[\mathrm{m}]$', [(fr'${axis}$', data[f'{axis}_m']) for axis in 'xz'] +
         [(fr'${axis}_d$', data[f'{axis}_ref_m']) for axis in 'xz']),
        (r'$v\;[\mathrm{m/s}]$', [(fr'$\dot{{{axis}}}$', np.gradient(data[f'{axis}_m'], t)) for axis in 'xz'] +
         [(fr'$\dot{{{axis}}}_d$', data[f'd{axis}_ref_m_s']) for axis in 'xz']),
    ])
    figure('force_adaptation', [
        (r'$f\;[\mathrm{N}]$', [(r'$f_d$', data['force_ref_N']), (r'$f_m$', data['normal_force_N']),
                                (r'$f$', truth), (r'$u_f$', data['normal_command_N'])]),
        (r'$\theta\;[\mathrm{deg}]$', [(r'$\hat\theta$', np.rad2deg(data['angle_estimate_rad'])),
                                       (r'$\bar\theta$', np.rad2deg(data['effective_angle_rad']))]),
    ])
    figure('joints', [
        (r'$q\;[\mathrm{rad}]$', [(fr'$q_{j}$', data[f'q_rad_{j}']) for j in range(1, 8)]),
        (r'$\dot q\;[\mathrm{rad/s}]$', [(fr'$\dot q_{j}$', data[f'dq_rad_s_{j}']) for j in range(1, 8)]),
        (r'$\tau\;[\mathrm{N\,m}]$', [(fr'$\tau_{j}$', data[f'tau_command_Nm_{j}']) for j in range(1, 8)]),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--half', type=Path)
    args = parser.parse_args()
    report, data, truth = check(args.run)
    plot(args.run, data, truth)
    print(json.dumps(report, indent=2))
    passed = report['passed']
    if args.half:
        half, finer, fine_truth = check(args.half)
        plot(args.half, finer, fine_truth)
        for key in ('config_sha256', 'force_target_N', 'offset_m', 'contact_model'):
            assert report[key] == half[key], f'Half-step run has different {key}'
        assert abs(report['physics_step_s'] - 2 * half['physics_step_s']) < 1e-12
        t = data['elapsed_s'] - report['contact_time_s']
        t_half = finer['elapsed_s'] - half['contact_time_s']
        active = (t >= 2) & (t <= t_half[-1])
        delta = [data[name][active] - np.interp(t[active], t_half, finer[name]) for name in ('x_m', 'z_m')]
        position_difference = float(np.max(np.hypot(*delta)))
        force_difference = peak(truth[active] - np.interp(t[active], t_half, fine_truth))
        comparison = dict(position_difference_m=position_difference, force_difference_N=force_difference,
                          passed=passed and half['passed'] and position_difference <= 0.0002 and force_difference <= 0.5)
        (args.run / 'tracking_step_comparison.json').write_text(json.dumps(comparison, indent=2) + '\n')
        print(json.dumps(comparison, indent=2))
        passed = comparison['passed']
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
