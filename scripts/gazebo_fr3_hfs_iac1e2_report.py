#!/usr/bin/env python3
"""Validate and plot the HFS IAC1E2 run from its ROS bag and contact log."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from gazebo_fr3_hfs_cartesian_force_report import JOINTS, PHASES, chart, plt, read_bag

CONTROLLER = 'cartesian_hybrid_iac1_controller'
PLUGIN = 'fr3_contact_controller/CartesianHybridIac1Controller'


def rms(values):
    return float(np.sqrt(np.mean(values**2)))


def analyze(run, figures):
    controllers = (run / 'list_controllers.txt').read_text().splitlines()
    assert any(line.split() == [CONTROLLER, PLUGIN, 'active'] for line in controllers)
    interfaces = (run / 'list_hardware_interfaces.txt').read_text()
    assert all(f'{joint}/effort [available] [claimed]' in interfaces for joint in JOINTS)
    robot = ET.parse(run / 'fr3_hfs.urdf')
    assert robot.findtext('ros2_control/hardware/plugin') == 'fr3_hmfc/HfsHardware'
    settings = yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text())
    params = settings[CONTROLLER]['ros__parameters']
    tracking, joints = read_bag(run / 'bag', f'/{CONTROLLER}/force_tracking', (29,))
    stamp, elapsed, target, f_ref, measured, compression, x, z, phase = tracking[:, :9].T
    command = tracking[:, 9:16]
    vz, _, xd, vxd, vx, fx, zd, vzd, fz, angle, estimate, rate, nominal = tracking[:, 16:].T

    phases = phase[np.r_[True, phase[1:] != phase[:-1]]].astype(int)
    assert phases.tolist() == [0, 1, 2, 3], f'Unexpected phase sequence {phases.tolist()}'
    terminal = np.flatnonzero(phase == 3)[0]
    assert np.all(command[-1] == 0.0), 'Terminal efforts did not reach zero'
    assert np.all(np.abs(command) <= [12, 12, 12, 12, 5, 5, 5])
    origin = np.median(stamp[:terminal] - elapsed[:terminal])
    t = stamp - origin
    stop = elapsed[terminal]
    active = phase == 2
    first, last = np.flatnonzero(active)[[0, -1]]
    assert abs(stop - elapsed[first] - params['run_duration_s']) < 0.03
    raw_compression = f_ref[active] + params['force_kp'] * (f_ref[active] - measured[active])
    np.testing.assert_allclose(compression[active], np.minimum(raw_compression, 10), atol=1e-12)

    contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
    ct = contact['sim_time_s'] - origin
    assert np.all(np.diff(ct) > 0) and ct[0] < 0 < stop < ct[-1]
    shown_contact = (ct >= 0) & (ct <= stop + 0.3)
    force = contact['force_N']
    confirmed = (ct >= t[first]) & (ct <= t[last])
    steady = confirmed & (ct >= t[first] + 0.5)
    min_confirmed = np.min(contact['force_min_N'][confirmed])
    assert min_confirmed > 0.0, 'Lost physical contact during the move'
    peak = int(np.argmax(np.where((ct >= 0) & (ct <= stop), contact['force_max_N'], 0)))
    assert np.all(contact['stem_clearance_min_m'][shown_contact] > 0.0)
    np.testing.assert_allclose(
        [x[0], z[0]], [np.interp(t[0], ct, contact[k]) for k in ('px_m', 'pz_m')], atol=1e-5)
    assert abs(angle[last] - nominal[last]) < abs(angle[first] - nominal[first])
    joint_time = joints[:, 0] - origin
    joint_window = (joint_time >= 0) & (joint_time <= stop + 0.3)
    jt = joint_time[joint_window][::10]
    q, dq, effort = np.split(joints[joint_window, 1:][::10], 3, axis=1)
    world = ET.parse(run / 'fr3_hfs.world.sdf')

    result = {
        'phase_sequence': [*PHASES[:2], 'force_control', 'complete'],
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'controller_rate_hz': settings['controller_manager']['ros__parameters']['update_rate'],
        'first_force_control_s': float(elapsed[first]),
        'terminal_time_s': float(stop),
        'telemetry_samples': len(tracking),
        'joint_state_samples': len(joints),
        'max_bag_clock_offset_s': float(np.max(np.abs(t[:terminal] - elapsed[:terminal]))),
        'reference_travel_mm': float(1e3 * (xd[last] - xd[first])),
        'actual_x_travel_mm': float(1e3 * (x[last] - x[first])),
        'end_x_error_mm': float(1e3 * (x[last] - xd[last])),
        'xz_position_rmse_mm': [1e3 * rms(x[active] - xd[active]),
                                 1e3 * rms(z[active] - zd[active])],
        'xz_velocity_rmse_mm_s': [1e3 * rms(vx[active] - vxd[active]),
                                   1e3 * rms(vz[active] - vzd[active])],
        'initial_estimate_deg': float(np.rad2deg(angle[first])),
        'final_estimate_deg': float(np.rad2deg(angle[last])),
        'force_feedback_mean_N': float(np.mean(measured[active])),
        'force_feedback_rmse_N': rms(measured[active] - f_ref[active]),
        'settled_normal_mean_N': float(np.mean(force[steady])),
        'settled_normal_rmse_N': rms(force[steady] - target[last]),
        'minimum_confirmed_normal_N': float(min_confirmed),
        'peak_normal_N': float(contact['force_max_N'][peak]),
        'peak_normal_time_s': float(ct[peak]),
        'min_stem_clearance_mm': float(1e3 * np.min(contact['stem_clearance_min_m'][shown_contact])),
        'max_active_joint_excursion_rad': np.max(
            np.abs(q[:, [1, 3]] - joints[np.argmin(np.abs(joint_time)), [2, 4]]), axis=0).tolist(),
        'peak_controller_effort_Nm': np.max(np.abs(command), axis=0).tolist(),
        'force_feedback_unsaturated': bool(np.all(raw_compression <= 10)),
        'final_effort_zero': True,
    }
    (run / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    np.savetxt(run / 'iac1e2_tracking.csv', np.column_stack([t, tracking]), delimiter=',',
               fmt='%.12g', comments='', header=','.join([
                   'aligned_time_s', 'bag_time_s', 'controller_time_s', 'target_N', 'reference_N',
                   'measured_N', 'compression_N', 'x_m', 'z_m', 'phase',
                   *[f'command_{i}_Nm' for i in range(1, 8)], 'vz_mps', 'max_vz_mps', 'xd_m',
                   'vxd_mps', 'vx_mps', 'Fx_N', 'zd_m', 'vzd_mps', 'Fz_N',
                   'effective_angle_rad', 'internal_estimate_rad', 'estimate_rate_rad_s',
                   'nominal_angle_rad',
               ]))

    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    a = elapsed[active]
    shown = t <= stop + 0.3
    chart(figures, 'tracking', [
        (r'$\Delta x\;[\mathrm{mm}]$', [(a, 1e3*(x[active]-xd[first]), '-', r'$x$'),
                                        (a, 1e3*(xd[active]-xd[first]), '--', r'$x_d$')]),
        (r'$\Delta z\;[\mathrm{\mu m}]$', [(a, 1e6*(z[active]-zd[first]), '-', r'$z$'),
                                          (a, 1e6*(zd[active]-zd[first]), '--', r'$z_d$')]),
        (r'$\dot{x}\;[\mathrm{mm/s}]$', [(a, 1e3*vx[active], '-', r'$\dot{x}$'),
                                        (a, 1e3*vxd[active], '--', r'$\dot{x}_d$')]),
        (r'$\dot{z}\;[\mathrm{mm/s}]$', [(a, 1e3*vz[active], '-', r'$\dot{z}$'),
                                        (a, 1e3*vzd[active], '--', r'$\dot{z}_d$')]),
    ])
    chart(figures, 'force-and-wrench', [
        (r'$f\;[\mathrm{N}]$', [(ct[shown_contact], force[shown_contact], '-', r'$f_n$'),
                                (t[shown], measured[shown], '-.', r'$f_m$'),
                                (t[shown], f_ref[shown], '--', r'$f_d$')]),
        (r'$u_f,\,F\;[\mathrm{N}]$', [(t[shown], compression[shown], '-', r'$u_f$'),
                                      (t[shown], fx[shown], '-.', r'$F_x$'),
                                      (t[shown], fz[shown], '--', r'$F_z$')]),
    ])
    chart(figures, 'adaptation', [
        (r'$\theta\;[\mathrm{deg}]$', [(a, np.rad2deg(angle[active]), '-', r'$\bar{\theta}$'),
                                       (a, np.rad2deg(estimate[active]), '-.', r'$\hat{\theta}$'),
                                       (a, np.rad2deg(nominal[active]), '--', r'$\theta$')]),
        (r'$\dot{\hat{\theta}}\;[\mathrm{deg/s}]$', [(a, np.rad2deg(rate[active]), '-', None)]),
    ])
    chart(figures, 'joints', [
        (ylabel, [(jt, values[:, i], '-', rf'${symbol}_{i+1}$') for i in range(7)])
        for ylabel, symbol, values in [(r'$q\;[\mathrm{rad}]$', 'q', q),
                                        (r'$\dot{q}\;[\mathrm{rad/s}]$', r'\dot{q}', dq)]
    ])
    chart(figures, 'effort', [
        (r'$\tau_c\;[\mathrm{N\,m}]$',
         [(t[shown], command[shown, i], '-', rf'$\tau_{{c,{i+1}}}$') for i in range(7)]),
        (r'$\tau\;[\mathrm{N\,m}]$',
         [(jt, effort[:, i], '-', rf'$\tau_{i+1}$') for i in range(7)]),
    ])
    print(json.dumps(result, indent=2))


def compare_gains(baseline, tuned, figures):
    runs = [baseline.resolve(), tuned.resolve()]
    settings = [yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text()) for run in runs]
    gains = [config[CONTROLLER]['ros__parameters'].pop('adaptation_gamma') for config in settings]
    assert 0 < gains[0] < gains[1] and settings[0] == settings[1], 'Expected only a gain increase'
    for model in ('fr3_hfs.urdf', 'fr3_hfs_bare_model.urdf', 'fr3_hfs.world.sdf'):
        descriptions = [(run / model).read_text().replace(str(run), '<run_dir>') for run in runs]
        assert descriptions[0] == descriptions[1], f'Mismatched model {model}'

    threshold_deg = 0.1
    angles, normal_forces, x_errors, z_errors = [], [], [], []
    result = {'threshold_deg': threshold_deg}
    for key, run, gain, style in zip(('baseline', 'tuned'), runs, gains, ('-', '--')):
        rows = np.genfromtxt(run / 'iac1e2_tracking.csv', delimiter=',', names=True)
        active = rows[rows['phase'] == 2]
        t = active['controller_time_s'] - active['controller_time_s'][0]
        angle = np.rad2deg(np.abs(active['effective_angle_rad'] - active['nominal_angle_rad']))
        stays_below = np.flatnonzero(np.maximum.accumulate(angle[::-1])[::-1] <= threshold_deg)
        contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
        ct = contact['sim_time_s'] - active['bag_time_s'][0]
        steady = (ct >= 0.5) & (ct <= t[-1])
        last_second = steady & (ct >= t[-1] - 1.0)
        normal = contact['force_N']
        label = rf'$\gamma={gain:g}$'
        angles.append((t, angle, style, label))
        normal_forces.append((ct[steady], normal[steady], style, label))
        x_errors.append((t, 1e3 * (active['x_m'] - active['xd_m']), style, label))
        z_errors.append((t, 1e6 * (active['z_m'] - active['zd_m']), style, label))

        metrics = json.loads((run / 'validation.json').read_text())
        assert metrics['phase_sequence'][-1] == 'complete' and metrics['final_effort_zero']
        result[key] = {
            'adaptation_gamma': gain,
            'initial_effective_angle_deg': metrics['initial_estimate_deg'],
            'final_effective_angle_deg': metrics['final_estimate_deg'],
            'time_reaches_and_stays_within_threshold_s':
                float(t[stays_below[0]]) if stays_below.size else None,
            'reference_travel_mm': metrics['reference_travel_mm'],
            'actual_x_travel_mm': metrics['actual_x_travel_mm'],
            'xz_position_rmse_mm': metrics['xz_position_rmse_mm'],
            'end_x_error_mm': metrics['end_x_error_mm'],
            'settled_normal_rmse_N': metrics['settled_normal_rmse_N'],
            'settled_normal_mean_N': metrics['settled_normal_mean_N'],
            'last_second_normal_mean_N': float(np.mean(normal[last_second])),
            'minimum_confirmed_normal_N': metrics['minimum_confirmed_normal_N'],
            'peak_normal_N': metrics['peak_normal_N'],
        }

    angles.append(([0, t[-1]], [threshold_deg, threshold_deg], ':', r'$0.1^{\circ}$'))
    normal_forces.append(([0.5, t[-1]], [active['target_N'][-1]] * 2, ':', r'$f_d$'))
    chart(figures, 'gain-comparison', [
        (r'$|\bar{\theta}-\theta|\;[\mathrm{deg}]$', angles),
        (r'$f_n\;[\mathrm{N}]$', normal_forces),
        (r'$x-x_d\;[\mathrm{mm}]$', x_errors),
        (r'$z-z_d\;[\mathrm{\mu m}]$', z_errors),
    ])
    (tuned / 'gain_comparison.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path)
    parser.add_argument('--baseline', type=Path, help='Processed run at the original gain')
    args = parser.parse_args()
    figures = args.figures or args.run / 'figures'
    analyze(args.run, figures)
    if args.baseline:
        compare_gains(args.baseline, args.run, figures)
