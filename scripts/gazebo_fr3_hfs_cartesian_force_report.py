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
          'no_contact', 'contact_lost', 'speed_limit']


def read_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='sqlite3'), ConverterOptions('', ''))
    tracking, joints = [], []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == TRACKING:
            tracking.append([stamp * 1e-9, *deserialize_message(data, Float64MultiArray).data])
        elif topic == '/joint_states':
            msg = deserialize_message(data, JointState)
            order = [msg.name.index(name) for name in JOINTS]
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            joints.append([t] + [values[i] for values in (msg.position, msg.velocity, msg.effort)
                                 for i in order])
    tracking, joints = np.array(tracking), np.array(joints)
    assert tracking.ndim == 2 and tracking.shape[1] == 16, 'Missing controller telemetry'
    assert joints.ndim == 2 and joints.shape[1] == 22, 'Missing seven-axis joint states'
    assert np.isfinite(tracking).all() and np.isfinite(joints).all()
    assert np.all(np.diff(tracking[:, 0]) >= 0) and np.all(np.diff(joints[:, 0]) >= 0)
    return tracking, joints


def chart(output, name, panels):
    fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(3.5, 1.22 * len(panels)),
                             layout='constrained')
    for ax, (ylabel, curves) in zip(axes, panels):
        for time, values, style, label in curves:
            ax.plot(time, values, style, linewidth=0.85, label=label)
        ax.set_ylabel(ylabel)
        if any(label for _, _, _, label in curves):
            ax.legend(loc='best', ncol=4, frameon=False, fontsize=7)
    axes[-1].set_xlabel(r'$t\;[\mathrm{s}]$')
    fig.savefig(output / f'{name}.pdf')
    fig.savefig(output / f'{name}.png', dpi=300)
    plt.close(fig)


def analyze(run, figures):
    controllers = (run / 'list_controllers.txt').read_text()
    assert re.search(rf'^{CONTROLLER}\s+fr3_joint_controller/CartesianForceController\s+active$',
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
    sim, elapsed, target, reference, measured, command, _, _, phase = tracking[:, :9].T
    running = (phase == 1) | (phase == 2)
    assert np.any(phase == 0) and np.any(running) and np.any(phase >= 3)
    t0 = np.median(sim[running] - elapsed[running])
    # After termination the controller freezes elapsed time and the force estimate.
    t = sim - t0
    terminal = np.flatnonzero(phase >= 3)[0]
    stop_time = t[terminal]
    shown = (t >= -0.26) & (t <= stop_time + 0.4)
    joint_time = joints[:, 0] - t0
    joint_mask = (joint_time >= -0.26) & (joint_time <= stop_time + 0.4)
    contact_time = contact['sim_time_s'] - t0
    contact_mask = (contact_time >= -0.26) & (contact_time <= stop_time + 0.4)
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
    u = tracking[:, 9:]
    assert np.all(np.abs(u) <= [12, 12, 12, 12, 5, 5, 5]) and np.all((command >= 0) & (command <= 10))
    assert np.all(u[-1] == 0), 'Terminal effort did not reach zero'

    result = {
        'terminal_phase': PHASES[int(phase[terminal])],
        'controller_reported_complete': bool(phase[terminal] == 3),
        'phase_sequence': [PHASES[int(i)] for i in phase[np.r_[True, phase[1:] != phase[:-1]]]],
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'telemetry_interval_s': float(np.median(np.diff(sim[running]))),
        'max_telemetry_clock_offset_s': float(np.max(np.abs(t[running] - elapsed[running]))),
        'telemetry_samples': int(np.count_nonzero(shown)),
        'joint_state_samples': int(np.count_nonzero(joint_mask)),
        'contact_samples': int(np.count_nonzero(contact_mask)),
        'first_physical_contact_s': float(contact_time[touch][0]) if np.any(touch) else None,
        'last_physical_contact_before_stop_s': float(contact_time[touch][-1]) if np.any(touch) else None,
        'first_regulating_sample_s': float(elapsed[phase == 2][0]) if np.any(phase == 2) else None,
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
    if np.any(plateau):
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
                   *[f'u{i}_Nm' for i in range(1, 8)], 'analytic_normal_N']))
    np.savetxt(run / 'joint_states.csv', np.column_stack([joint_time, joints]),
               delimiter=',', comments='', header=','.join(['time_s', 'sim_time_s'] + [
                   f'{name}{i}_{unit}' for name, unit in [('q', 'rad'), ('dq', 'rad_s'), ('effort', 'Nm')]
                   for i in range(1, 8)]))

    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    ct = contact_time[contact_mask]
    ts = t[shown]
    chart(figures, 'force', [
        (r'$F\;[\mathrm{N}]$', [
            (ts, reference[shown], '--', r'$F_\mathrm{ref}$'),
            (t[running], measured[running], '-', r'$\hat F$'),
            (ct, peak[contact_mask], '-', r'$F_{n,\max}$')]),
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
        (r'$v_z\;[\mathrm{mm/s}]$', [(ct, 1000 * contact['vz_mps'][contact_mask], '-', None)]),
    ])
    chart(figures, 'effort', [
        (r'$u_i\;[\mathrm{N\,m}]$', [
            (ts, u[shown, i-1], '-', rf'$u_{i}$') for i in range(1, 8)]),
        (r'$\tau_i\;[\mathrm{N\,m}]$', [
            (jt, joints[joint_mask, 14+i], '-', rf'$\tau_{i}$') for i in range(1, 8)]),
    ])
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path, help='Figure output directory (default: RUN/figures)')
    args = parser.parse_args()
    analyze(args.run, args.figures or args.run / 'figures')
