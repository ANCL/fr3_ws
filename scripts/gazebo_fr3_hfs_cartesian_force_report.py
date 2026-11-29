#!/usr/bin/env python3
"""Extract the HFS Cartesian force experiment and plot force and motion."""
import argparse
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import yaml

CONTROLLER = 'cartesian_force_controller'
TRACKING = f'/{CONTROLLER}/force_tracking'
JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
PHASES = ['taring', 'seeking_contact', 'regulating', 'complete', 'invalid_state',
          'force_limit', 'workspace_limit', 'joint_limit', 'jacobian_limit',
          'no_contact', 'contact_lost', 'speed_limit', 'settling', 'settling_timed_out',
          'tare_timeout']


def read_bag(path, tracking_topic=TRACKING, tracking_columns=(16, 18), *, storage_id='sqlite3'):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id=storage_id), ConverterOptions('', ''))
    tracking, joints = [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == tracking_topic:
            tracking.append([stamp * 1e-9, *deserialize_message(data, Float64MultiArray).data])
        elif topic == '/joint_states':
            msg = deserialize_message(data, JointState)
            order = [msg.name.index(name) for name in JOINTS]
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            joints.append([t] + [values[i] for values in (msg.position, msg.velocity, msg.effort)
                                 for i in order])
    tracking, joints = np.array(tracking), np.array(joints)
    assert tracking.ndim == 2 and tracking.shape[1] in tracking_columns, 'Invalid controller telemetry'
    assert joints.ndim == 2 and joints.shape[1] == 22, 'Missing seven-axis joint states'
    assert np.isfinite(tracking).all() and np.isfinite(joints).all()
    assert np.all(np.diff(tracking[:, 0]) >= 0) and np.all(np.diff(joints[:, 0]) >= 0)
    return tracking, joints


def chart(output, name, panels, *, legend_columns=4, columns=1):
    rows = len(panels) // columns
    fig, axes = plt.subplots(rows, columns, sharex=True, squeeze=False,
                             figsize=(3.5 * columns, max(1.6, 1.22 * rows)),
                             layout='constrained')
    for ax, (ylabel, curves) in zip(axes.flat, panels):
        for time, values, style, label in curves:
            ax.plot(time, values, style, linewidth=0.85, label=label)
        ax.set_ylabel(ylabel)
        if any(label for _, _, _, label in curves):
            ax.legend(loc='best', ncol=legend_columns, frameon=False, fontsize=7)
    for ax in axes[-1]:
        ax.set_xlabel(r'$t\;[\mathrm{s}]$')
    fig.savefig(output / f'{name}.pdf')
    fig.savefig(output / f'{name}.png', dpi=300)
    plt.close(fig)


def analyze(run, figures):
    controllers = (run / 'list_controllers.txt').read_text()
    assert re.search(rf'^{CONTROLLER}\s+fr3_(joint|contact)_controller/'
                     r'CartesianForce(?:Vertical)?Controller\s+active$',
                     controllers, re.MULTILINE)
    interfaces = (run / 'list_hardware_interfaces.txt').read_text()
    assert all(f'{joint}/effort [available] [claimed]' in interfaces for joint in JOINTS)
    assert all(f'fr3_tcp/force.{axis}' in interfaces for axis in 'xyz')

    tracking, joints = read_bag(run / 'bag')
    # An interrupted Gazebo process can leave its last buffered CSV row incomplete.
    lines = (run / 'contact.csv').read_text().splitlines(keepends=True)
    if not lines[-1].endswith('\n'):
        lines.pop()
    contact = np.genfromtxt(lines, delimiter=',', names=True)
    assert np.all(np.diff(contact['sim_time_s']) > 0)
    assert all(np.isfinite(contact[name]).all() for name in contact.dtype.names)
    integrated_tare = tracking.shape[1] == 18
    phase_names = PHASES.copy()
    if integrated_tare:
        phase_names[2] = 'force_control'
    sim, elapsed, target, reference, measured, command, _, _, phase = tracking[:, :9].T
    taring = phase == 0
    running = (phase == 1) | (phase == 2)
    terminal_samples = np.isin(phase, [*range(3, 12), 13, 14])
    assert np.any(terminal_samples)
    timed = (taring | running) if integrated_tare else running
    # After termination the controller freezes elapsed time and the force estimate.
    terminal = np.flatnonzero(terminal_samples)[0]
    t0 = np.median(sim[timed] - elapsed[timed]) if np.any(timed) else sim[terminal] - elapsed[terminal]
    t = sim - t0
    stop_time = t[terminal]
    start_time = 0.0 if integrated_tare else -0.26
    shown = (t >= start_time) & (t <= stop_time + 0.4)
    joint_time = joints[:, 0] - t0
    joint_mask = (joint_time >= start_time) & (joint_time <= stop_time + 0.4)
    contact_time = contact['sim_time_s'] - t0
    contact_mask = (contact_time >= start_time) & (contact_time <= stop_time + 0.4)
    exercise = (contact_time >= 0.0) & (contact_time <= stop_time)
    assert joint_time[0] < 0.0 and joint_time[-1] >= stop_time + 0.15
    assert contact_time[0] < 0.0 and contact_time[-1] >= stop_time + 0.15
    q0 = joints[np.argmin(np.abs(joint_time)), 1:8]
    q_delta_deg = np.rad2deg(joints[:, 1:8] - q0)

    world = ET.parse(run / 'fr3_hfs.world.sdf')
    table = world.find(".//model[@name='fr3_hfs_table']")
    plane = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2]) / 2
    gap_mm = (contact['contact_z_m'] - plane) * 1000
    normal, peak = contact['force_N'], contact['force_max_N']
    touch = exercise & (peak > 0.0)
    normal_at_feedback = np.interp(sim, contact['sim_time_s'], normal)
    params = yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text())[CONTROLLER]['ros__parameters']
    ramp, duration = params.get('force_ramp', 2.0), params.get('run_duration', 6.0)
    plateau = (phase == 2) & (elapsed >= ramp) & (elapsed <= duration - ramp)
    plateau_physics = exercise & (contact_time >= ramp) & (contact_time <= duration - ramp)
    if integrated_tare:
        plateau = (phase == 2) & np.isclose(reference, target, rtol=0, atol=1e-9)
        if np.any(plateau):
            plateau_physics = (contact_time >= t[plateau][0]) & (contact_time <= t[plateau][-1])
    u = tracking[:, 9:16]
    assert np.all(np.abs(u) <= [12, 12, 12, 12, 5, 5, 5]) and np.all((command >= 0) & (command <= 10))
    assert np.all(u[-1] == 0), 'Terminal effort did not reach zero'

    onset_key = 'first_force_phase_sample_s' if integrated_tare else 'first_regulating_sample_s'
    result = {
        'time_origin': 'activation' if integrated_tare else 'tare_end',
        'terminal_phase': phase_names[int(phase[terminal])],
        'controller_reported_complete': bool(phase[terminal] == 3),
        'phase_sequence': [phase_names[int(i)] for i in phase[np.r_[True, phase[1:] != phase[:-1]]]],
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'telemetry_interval_s': float(np.median(np.diff(sim[shown]))),
        'max_telemetry_clock_offset_s': float(np.max(np.abs(t[timed] - elapsed[timed]))) if np.any(timed) else None,
        'telemetry_samples': int(np.count_nonzero(shown)),
        'joint_state_samples': int(np.count_nonzero(joint_mask)),
        'contact_samples': int(np.count_nonzero(contact_mask)),
        'first_physical_contact_s': float(contact_time[touch][0]) if np.any(touch) else None,
        'last_physical_contact_before_stop_s': float(contact_time[touch][-1]) if np.any(touch) else None,
        onset_key: float(elapsed[phase == 2][0]) if np.any(phase == 2) else None,
        'terminal_controller_elapsed_s': float(elapsed[terminal]),
        'feedback_at_termination_N': float(measured[terminal]),
        'contact_at_termination_N': float(normal_at_feedback[terminal]),
        'peak_normal_force_until_stop_N': float(np.max(peak[exercise])),
        'min_signed_gap_until_stop_mm': float(np.min(gap_mm[exercise])),
        'initial_gap_mm': float(np.interp(t0, contact['sim_time_s'], gap_mm)),
        'min_stem_clearance_until_stop_mm': float(1000 * np.min(contact['stem_clearance_min_m'][exercise])),
        'peak_sphere_vertical_speed_until_stop_mm_s': float(1000 * np.max(np.abs(contact['vz_mps'][exercise]))),
        'peak_abs_joint_commands_Nm': np.max(np.abs(u[shown]), axis=0).tolist(),
        'peak_joint_excursion_until_stop_deg': np.max(
            np.abs(q_delta_deg[joint_mask & (joint_time <= stop_time)]), axis=0).tolist(),
        'peak_joint_speed_until_stop_rad_s': np.max(
            np.abs(joints[joint_mask & (joint_time <= stop_time), 8:15]), axis=0).tolist(),
        'joint_excursion_at_plot_end_deg': q_delta_deg[joint_mask][-1].tolist(),
        'final_commands_zero': True,
    }
    extra_columns = []
    if integrated_tare:
        vertical_speed, speed_limit = tracking[:, 16:18].T
        extra_columns = ['ee_vz_mps', 'max_vertical_speed_mps']
        result.update(
            max_abs_ee_vertical_speed_mps=float(np.max(np.abs(vertical_speed[:terminal + 1]))),
            vertical_speed_guard_mps=float(speed_limit[0]),
            peak_abs_joint_commands_during_tare_Nm=np.max(np.abs(u[taring]), axis=0).tolist()
            if np.any(taring) else None,
        )
    if phase[terminal] == 14:
        # Reconstruct the stationary window from the sampled joint states.
        before_timeout = (joint_time >= 0.0) & (joint_time < stop_time)
        tare_time = joint_time[before_timeout]
        position_violation = np.abs(joints[before_timeout, 1:8] - q0) > 0.02
        tare_speed = np.abs(joints[before_timeout, 8:15])
        speed_violation = tare_speed > 0.02
        stationary = ~np.any(position_violation | speed_violation, axis=1)
        blocks = np.flatnonzero(np.diff(np.r_[False, stationary, False])).reshape(-1, 2)
        result.update(
            longest_sampled_stationary_span_s=max(
                (float(tare_time[end-1] - tare_time[start]) for start, end in blocks), default=0.0),
            tare_speed_violation_samples=np.count_nonzero(speed_violation, axis=0).tolist(),
            tare_position_violation_samples=np.count_nonzero(position_violation, axis=0).tolist(),
        )
    if np.any(plateau) and np.any(plateau_physics):
        result.update({
            'plateau_samples': int(np.count_nonzero(plateau)),
            'plateau_feedback_mean_N': float(np.mean(measured[plateau])),
            'plateau_feedback_rmse_N': float(np.sqrt(np.mean((measured[plateau] - reference[plateau])**2))),
            'plateau_contact_mean_N': float(np.mean(normal[plateau_physics])),
            'plateau_contact_rmse_N': float(np.sqrt(np.mean((normal[plateau_physics] - target[0])**2))),
            'plateau_contact_peak_N': float(np.max(peak[plateau_physics])),
            'plateau_contact_fraction': float(np.mean(normal[plateau_physics] > 0)),
        })

    (run / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    np.savetxt(run / 'force_tracking.csv', np.column_stack([t, tracking, normal_at_feedback]),
               delimiter=',', comments='', header=','.join([
                   'time_s', 'bag_sim_time_s', 'controller_elapsed_s', 'target_N', 'reference_N',
                   'measured_N', 'command_N', 'ee_x_m', 'ee_z_m', 'phase',
                   *[f'u{i}_Nm' for i in range(1, 8)], *extra_columns, 'analytic_normal_N']))
    np.savetxt(run / 'joint_states.csv', np.column_stack([joint_time, joints]),
               delimiter=',', comments='', header=','.join(['time_s', 'sim_time_s'] + [
                   f'{name}{i}_{unit}' for name, unit in [('q', 'rad'), ('dq', 'rad_s'), ('effort', 'Nm')]
                   for i in range(1, 8)]))

    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    ct = contact_time[contact_mask]
    ts = t[shown]
    force_curves = [
        (ts, reference[shown], '--', r'$F_\mathrm{ref}$'),
        (t[running], measured[running], '-', r'$\hat F$'),
        (ct, peak[contact_mask], '-', r'$F_{n,\max}$')]
    speed_curves = [(ct, 1000 * contact['vz_mps'][contact_mask], '-', r'$v_{z,\mathrm{sphere}}$')]
    if integrated_tare:
        force_curves.append((t[taring], measured[taring], ':', r'$\hat F_\mathrm{tare}$'))
        speed_curves.append((t[timed], 1000 * vertical_speed[timed], '--', r'$v_{z,\mathrm{EE}}$'))
        speed_curves.extend([
            (ts, 1000 * speed_limit[shown], 'k:', r'$\pm v_{z,\max}$'),
            (ts, -1000 * speed_limit[shown], 'k:', None)])
    chart(figures, 'force', [
        (r'$F\;[\mathrm{N}]$', force_curves),
        (r'$F_\mathrm{cmd}\;[\mathrm{N}]$', [(ts, command[shown], '-', None)]),
        (r'$g\;[\mathrm{mm}]$', [(ct, gap_mm[contact_mask], '-', None)]),
    ])
    jt = joint_time[joint_mask]
    hold = r'$q_{i,0}$'
    chart(figures, 'motion', [
        (r'$\Delta q_i\;[{}^\circ]$', [(jt, np.zeros_like(jt), 'k--', hold)] + [
            (jt, q_delta_deg[joint_mask, i-1], '-', rf'$q_{i}$') for i in range(1, 8)]),
        (r'$\dot q_i\;[\mathrm{rad/s}]$', [(jt, np.zeros_like(jt), 'k--', r'$\dot q_{i,0}$')] + [
            (jt, joints[joint_mask, 7+i], '-', rf'$\dot q_{i}$') for i in range(1, 8)]),
        (r'$v_z\;[\mathrm{mm/s}]$', speed_curves),
    ])
    chart(figures, 'effort', [
        (r'$u_i\;[\mathrm{N\,m}]$', [
            (ts, u[shown, i-1], '-', rf'$u_{i}$') for i in range(1, 8)]),
        (r'$\tau_i\;[\mathrm{N\,m}]$', [
            (jt, joints[joint_mask, 14+i], '-', rf'$\tau_{i}$') for i in range(1, 8)]),
    ])
    if phase[terminal] == 14:
        chart(figures, 'tare', [
            (r'$|\dot q_i|\;[\mathrm{rad/s}]$', [
                (tare_time, tare_speed[:, 6], '-', r'$|\dot q_7|$'),
                (tare_time, np.max(tare_speed[:, :6], axis=1), '-', r'$\max_{i=1,\ldots,6}|\dot q_i|$'),
                (tare_time, np.full_like(tare_time, 0.02), 'k--', r'$\dot q_\mathrm{tol}$')]),
        ])
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path, help='Figure output directory (default: RUN/figures)')
    args = parser.parse_args()
    analyze(args.run, args.figures or args.run / 'figures')
