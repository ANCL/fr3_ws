#!/usr/bin/env python3
"""Analyze the FR3 HFS Cartesian hybrid experiment from the recorded ROS bag."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from gazebo_fr3_hfs_cartesian_force_report import JOINTS, PHASES, chart, plt, read_bag

CONTROLLER = 'cartesian_hybrid_controller'
PHASE_NAMES = [*PHASES, 'x_tracking_limit', 'x_speed_limit']
PHASE_NAMES[2] = 'force_control'


def save_csv(path, values, columns):
    np.savetxt(path, values, delimiter=',', comments='', header=','.join(columns), fmt='%.12g')


def rms(error):
    return float(np.sqrt(np.mean(error**2)))


def analyze(run, figures):
    controllers = (run / 'list_controllers.txt').read_text().splitlines()
    expected = [CONTROLLER, 'fr3_contact_controller/CartesianHybridController', 'active']
    assert any(line.split() == expected for line in controllers), 'Hybrid plugin was not active'
    interfaces = (run / 'list_hardware_interfaces.txt').read_text()
    assert all(f'{joint}/effort [available] [claimed]' in interfaces for joint in JOINTS)
    assert all(f'fr3_tcp/force.{axis}' in interfaces for axis in 'xyz')
    robot = ET.parse(run / 'fr3_hfs.urdf')
    assert robot.findtext('ros2_control/hardware/plugin') == 'fr3_hmfc/HfsHardware'
    settings = yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text())
    params = settings[CONTROLLER]['ros__parameters']
    tracking, joints = read_bag(run / 'bag', f'/{CONTROLLER}/force_tracking', (22,))
    sim, elapsed, target, f_ref, f_hat, compression, x, z, phase = tracking[:, :9].T
    effort = tracking[:, 9:16]
    vz, _, x_ref, vx_ref, vx, wrench_x = tracking[:, 16:].T
    assert np.all(np.abs(effort) <= [12, 12, 12, 12, 5, 5, 5])
    assert np.all((compression >= 0) & (compression <= 10))
    terminal = np.flatnonzero((phase >= 3) & ~np.isin(phase, [12, 13]))[0]
    assert np.all(effort[-1] == 0), 'Terminal effort did not reach zero'
    origin = np.median(sim[:terminal] - elapsed[:terminal])
    t = sim - origin
    stop = elapsed[terminal]
    shown = t <= stop + 0.4

    world = ET.parse(run / 'fr3_hfs.world.sdf')
    table = world.find(".//model[@name='fr3_hfs_table']")
    plane = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2]) / 2
    # An interrupted Gazebo process may leave an incomplete final CSV row.
    lines = (run / 'contact.csv').read_text().splitlines(keepends=True)
    if not lines[-1].endswith('\n'):
        lines.pop()
    contact = np.genfromtxt(lines, delimiter=',', names=True)
    ct = contact['sim_time_s'] - origin
    assert np.all(np.diff(ct) > 0) and all(np.isfinite(contact[k]).all() for k in contact.dtype.names)
    normal, normal_min, normal_peak = (contact[name] for name in
                                      ('force_N', 'force_min_N', 'force_max_N'))
    gap = contact['contact_z_m'] - plane
    physics = (ct >= 0) & (ct <= stop)
    assert ct[0] < 0 and ct[-1] > stop
    contact_plot = (ct >= 0) & (ct <= stop + 0.4)
    touch = physics & (normal_peak > 0)

    jt = joints[:, 0] - origin
    joint_plot = (jt >= 0) & (jt <= stop + 0.4)
    assert jt[0] < 0 and jt[-1] > stop
    q, dq, tau = np.split(joints[:, 1:], 3, axis=1)
    q_delta = np.rad2deg(q - q[np.argmin(np.abs(jt))])
    motion = phase == 2
    plateau = motion & np.isclose(f_ref, target, rtol=0, atol=1e-9)
    result = {
        'terminal_phase': PHASE_NAMES[int(phase[terminal])],
        'terminal_time_s': float(stop),
        'phase_sequence': [PHASE_NAMES[int(i)] for i in phase[np.r_[True, phase[1:] != phase[:-1]]]],
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'controller_update_rate_hz': settings['controller_manager']['ros__parameters']['update_rate'],
        'telemetry_interval_s': float(np.median(np.diff(elapsed[:terminal]))),
        'max_bag_clock_offset_s': float(np.max(np.abs(t[:terminal] - elapsed[:terminal]))),
        'telemetry_samples': len(tracking),
        'joint_state_samples': len(joints),
        'contact_samples': len(contact),
        'plane_height_m': plane,
        'initial_gap_mm': float(1000 * np.interp(0, ct, gap)),
        'min_gap_mm': float(1000 * np.min(gap[physics])),
        'min_stem_clearance_mm': float(1000 * np.min(contact['stem_clearance_min_m'][physics])),
        'first_contact_s': float(ct[touch][0]) if np.any(touch) else None,
        'peak_normal_force_N': float(np.max(normal_peak[physics])),
        'max_abs_controller_effort_Nm': np.max(np.abs(effort), axis=0).tolist(),
        'final_effort_zero': True,
    }
    if np.any(motion):
        indices = np.flatnonzero(motion)
        first, last = indices[0], indices[-1]
        end_of_move = elapsed[first] + params['x_motion_s']
        end_hold = motion & (elapsed >= end_of_move) & (elapsed < end_of_move + params['x_final_hold_s'])
        result.update(
            first_force_control_s=float(elapsed[first]),
            sampled_x_reference_travel_mm=float(1000 * (x_ref[last] - x_ref[first])),
            sampled_x_actual_travel_mm=float(1000 * (x[last] - x[first])),
            x_rmse_mm=1000 * rms(x[motion] - x_ref[motion]),
            x_max_abs_error_mm=float(1000 * np.max(np.abs(x[motion] - x_ref[motion]))),
            vx_rmse_mm_s=1000 * rms(vx[motion] - vx_ref[motion]),
            end_hold_x_mean_error_mm=float(1000 * np.mean(x[end_hold] - x_ref[end_hold]))
            if np.any(end_hold) else None,
            max_abs_software_ee_vz_mm_s=float(1000 * np.max(np.abs(vz[motion]))),
            peak_abs_x_wrench_N=float(np.max(np.abs(wrench_x[motion]))),
        )
    if np.any(plateau):
        start, end = t[plateau][[0, -1]]
        plate_physics = (ct >= start) & (ct <= end)
        result.update(
            sampled_force_plateau_s=float(end - start),
            plateau_feedback_mean_N=float(np.mean(f_hat[plateau])),
            plateau_feedback_rmse_N=rms(f_hat[plateau] - f_ref[plateau]),
            plateau_normal_mean_N=float(np.mean(normal[plate_physics])),
            plateau_normal_rmse_N=rms(normal[plate_physics] - params['force_target']),
            plateau_min_normal_N=float(np.min(normal_min[plate_physics])),
        )
    (run / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    save_csv(run / 'hybrid_tracking.csv',
             np.column_stack([t, tracking, np.interp(t, ct, normal)]), [
                 'time_s', 'bag_sim_time_s', 'controller_elapsed_s', 'target_N', 'reference_N',
                 'estimate_N', 'compression_N', 'x_m', 'z_m', 'phase',
                 *[f'u{i}_Nm' for i in range(1, 8)], 'vz_mps', 'max_vz_mps', 'x_ref_m',
                 'vx_ref_mps', 'vx_mps', 'wrench_x_N', 'analytic_normal_N',
             ])
    save_csv(run / 'joint_states.csv', np.column_stack([jt, joints]), [
        'time_s', 'sim_time_s', *[f'{key}{i}_{unit}'
                                 for key, unit in [('q', 'rad'), ('dq', 'rad_s'), ('effort', 'Nm')]
                                 for i in range(1, 8)],
    ])

    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    x0 = x_ref[motion][0] if np.any(motion) else x[0]
    chart(figures, 'cartesian', [
        (r'$\Delta x\;[\mathrm{mm}]$', [
            (t[:terminal], 1000 * (x[:terminal] - x0), '-', r'$x$'),
            (t[motion], 1000 * (x_ref[motion] - x0), '--', r'$x_\mathrm{ref}$')]),
        (r'$v_x\;[\mathrm{mm/s}]$', [
            (t[motion], 1000 * vx[motion], '-', r'$v_x$'),
            (t[motion], 1000 * vx_ref[motion], '--', r'$v_{x,\mathrm{ref}}$')]),
        (r'$\Delta z\;[\mathrm{mm}]$', [
            (t[:terminal], 1000 * (z[:terminal] - z[0]), '-', None)]),
        (r'$v_z\;[\mathrm{mm/s}]$', [
            (t[:terminal], 1000 * vz[:terminal], '-', r'$v_{z,\mathrm{EE}}$'),
            (ct[contact_plot], 1000 * contact['vz_mps'][contact_plot], '--', r'$v_{z,\mathrm{sphere}}$')]),
    ])
    chart(figures, 'force', [
        (r'$F_z\;[\mathrm{N}]$', [
            (t[shown], f_ref[shown], '--', r'$F_\mathrm{ref}$'),
            (t[:terminal], f_hat[:terminal], '-', r'$\hat F$'),
            (ct[contact_plot], normal_peak[contact_plot], '-', r'$F_{n,\max}$')]),
        (r'$F_\mathrm{cmd}\;[\mathrm{N}]$', [
            (t[shown], compression[shown], '-', r'$F_\mathrm{cmd}$'),
            (t[shown], wrench_x[shown], '--', r'$F_{x,\mathrm{cmd}}$')]),
        (r'$g\;[\mathrm{mm}]$', [(ct[contact_plot], 1000 * gap[contact_plot], '-', None)]),
    ])

    def joint_curves(time, mask, values, symbol):
        return [(time[mask], values[mask, i], '-', rf'${symbol}_{i+1}$') for i in range(7)]

    with plt.rc_context({'axes.ymargin': 0.25}):
        chart(figures, 'joints', [
            (r'$\Delta q_i\;[{}^\circ]$', joint_curves(jt, joint_plot, q_delta, 'q')),
            (r'$\dot q_i\;[\mathrm{rad/s}]$', joint_curves(jt, joint_plot, dq, r'\dot q')),
        ])
    chart(figures, 'effort', [
        (r'$u_i\;[\mathrm{N\,m}]$', joint_curves(t, shown, effort, 'u')),
        (r'$\tau_i\;[\mathrm{N\,m}]$', joint_curves(jt, joint_plot, tau, r'\tau')),
    ])
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path, help='Figure directory (default: RUN/figures)')
    args = parser.parse_args()
    analyze(args.run, args.figures or args.run / 'figures')
