#!/usr/bin/env python3
"""Extract, verify, and plot the gazebo-fr3-hfs joint-effort experiment."""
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
from rosidl_runtime_py.utilities import get_message

TRACKING = '/joint_effort_controller/joint2_tracking'
JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]


def read_bag(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='sqlite3'), ConverterOptions('', ''))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types()}
    tracking, joints = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in (TRACKING, '/joint_states'):
            continue
        msg = deserialize_message(data, types[topic])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == TRACKING:
            tracking.append([stamp, msg.set_point, msg.process_value, msg.process_value_dot,
                             msg.error, msg.time_step, msg.command])
        else:
            order = [msg.name.index(name) for name in JOINTS]
            joints.append([stamp] + [values[i] for values in
                          (msg.position, msg.velocity, msg.effort) for i in order])
    return np.array(tracking), np.array(joints)


def check(run):
    active = (run / 'list_controllers.txt').read_text()
    interfaces = (run / 'list_hardware_interfaces.txt').read_text()
    assert re.search(r'^joint_effort_controller\s+'
                     r'(fr3_joint_controller/JointEffortController|fr3_contact_controller/JointController)'
                     r'\s+active$',
                     active, re.MULTILINE)
    assert all(f'{name}/effort [available] [claimed]' in interfaces for name in JOINTS)

    tracking, joints = read_bag(run / 'bag')
    contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
    assert tracking.ndim == joints.ndim == 2
    assert np.all(np.isfinite(tracking)) and np.all(np.isfinite(joints))
    assert all(np.all(np.isfinite(contact[field])) for field in contact.dtype.names)
    stamp, reference, position, velocity, error, dt, command = tracking.T
    assert np.all(np.diff(stamp) > 0)
    assert np.all(np.diff(joints[:, 0]) >= 0)
    assert np.all(np.diff(contact['sim_time_s']) > 0)
    assert stamp[-1] - stamp[0] >= 7.9
    assert np.all(dt > 0)

    # The first telemetry sample follows 20 control cycles.
    start = stamp[0] - 20 * dt[0]
    duration = stamp[-1] - start
    t = stamp - start
    joints = joints[(joints[:, 0] >= start) & (joints[:, 0] <= stamp[-1])]
    assert joints[0, 0] <= start + 0.025 and joints[-1, 0] >= stamp[-1] - 0.025
    assert contact['sim_time_s'][0] <= start and contact['sim_time_s'][-1] >= stamp[-1] - 0.002
    contact = contact[(contact['sim_time_s'] >= start) & (contact['sim_time_s'] <= stamp[-1])]
    robot = ET.parse(run / 'fr3_hfs.urdf').getroot()
    world = ET.parse(run / 'fr3_hfs.world.sdf').getroot()
    model = robot.find('ros2_control')
    initial = np.array([float(model.findtext(f"joint[@name='{name}']/state_interface"
                                            "[@name='position']/param")) for name in JOINTS])
    table = world.find(".//model[@name='fr3_hfs_table']")
    plane_z = float(table.findtext('pose').split()[2]) + float(
        table.findtext('link/collision/geometry/box/size').split()[2]) / 2

    amplitude = np.deg2rad(2)
    peak = int(np.argmax(reference))
    q_initial = float(reference[-1])
    assert 2.95 < t[peak] < 3.05
    np.testing.assert_allclose(reference[peak] - q_initial, amplitude, atol=1e-5, rtol=0)
    np.testing.assert_allclose(reference[t > 6.05], q_initial, atol=1e-10, rtol=0)
    np.testing.assert_allclose(error, reference - position, atol=1e-12, rtol=0)
    assert np.max(np.abs(command)) <= 2.0 + 1e-12

    # Recover the reference velocity from the published sin^4 position reference.
    sin_phase = np.clip((reference - q_initial) / amplitude, 0, 1) ** 0.25
    cos_phase = np.sqrt(1 - sin_phase**2)
    cos_phase[peak + 1:] *= -1
    velocity_reference = 4 * amplitude * np.pi / 6 * sin_phase**3 * cos_phase
    velocity_error = velocity_reference - velocity
    motion = t <= 6.0
    settled = t >= 7.0
    q_delta = joints[:, 1:8] - initial
    q_delta[:, 1] = joints[:, 2] - q_initial
    tau = joints[:, 15:22]
    gap = contact['contact_z_m'] - plane_z
    contact_time = contact['sim_time_s'][contact['force_max_N'] > 0] - start

    def rms(values):
        return float(np.sqrt(np.mean(values**2)))

    result = {
        'passed': True,
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'telemetry_samples': len(t),
        'joint_state_samples': len(joints),
        'contact_samples': len(contact),
        'duration_s': float(duration),
        'median_update_period_s': float(np.median(dt)),
        'median_tracking_interval_s': float(np.median(np.diff(stamp))),
        'max_tracking_interval_s': float(np.max(np.diff(stamp))),
        'joint2_reference_amplitude_deg': float(np.rad2deg(reference[peak] - q_initial)),
        'joint2_actual_peak_offset_deg': float(np.rad2deg(np.max(position - q_initial))),
        'joint2_position_motion_rmse_deg': rms(np.rad2deg(error[motion])),
        'joint2_peak_position_error_deg': float(np.rad2deg(np.max(np.abs(error)))),
        'joint2_hold_rmse_deg_after_7s': rms(np.rad2deg(error[settled])),
        'joint2_velocity_motion_rmse_deg_s': rms(np.rad2deg(velocity_error[motion])),
        'joint2_peak_velocity_error_deg_s': float(np.rad2deg(np.max(np.abs(velocity_error)))),
        'joint2_peak_command_Nm': float(np.max(np.abs(command))),
        'peak_joint_displacement_deg': np.rad2deg(np.max(np.abs(q_delta), axis=0)).tolist(),
        'peak_joint_speed_rad_s': np.max(np.abs(joints[:, 8:15]), axis=0).tolist(),
        'peak_joint_effort_state_Nm': np.max(np.abs(tau), axis=0).tolist(),
        'contact_peak_N': float(np.max(contact['force_max_N'])),
        'first_contact_s': float(contact_time[0]) if len(contact_time) else None,
        'last_contact_s': float(contact_time[-1]) if len(contact_time) else None,
        'contact_last_sample_N': float(contact['force_N'][-1]),
        'initial_sphere_clearance_mm': float(gap[0] * 1000),
        'minimum_sphere_clearance_mm': float(np.min(gap) * 1000),
        'minimum_stem_clearance_mm': float(np.min(contact['stem_clearance_min_m']) * 1000),
    }
    (run / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    np.savetxt(run / 'joint2_tracking.csv',
               np.column_stack([t, tracking, velocity_reference]), delimiter=',', comments='',
               header='time_s,sim_time_s,q2_ref_rad,q2_rad,dq2_rad_s,error_rad,period_s,command_Nm,dq2_ref_rad_s')
    np.savetxt(run / 'joint_states.csv', joints, delimiter=',', comments='',
               header=','.join(['sim_time_s'] + [f'{key}{i}_{unit}' for key, unit in
                               [('q', 'rad'), ('dq', 'rad_s'), ('effort', 'Nm')] for i in range(1, 8)]))
    print(json.dumps(result, indent=2))
    return start, t, tracking, q_initial, velocity_reference, joints, q_delta, contact, gap


def plot(data, output):
    start, t, tracking, q_initial, velocity_reference, joints, q_delta, contact, gap = data
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    output.mkdir(parents=True, exist_ok=True)

    def chart(filename, time, panels):
        fig, axes = plt.subplots(len(panels), 1, sharex=True, figsize=(3.5, 1.15 * len(panels)),
                                 layout='constrained')
        for ax, (ylabel, curves) in zip(axes, panels):
            for label, values, style in curves:
                ax.plot(time, values, style, linewidth=0.85, label=label)
            ax.set_ylabel(ylabel)
            if any(label for label, _, _ in curves):
                ax.legend(loc='best', ncol=min(4, len(curves)), frameon=False, fontsize=7)
        axes[-1].set_xlabel(r'$t\;[\mathrm{s}]$')
        fig.savefig(output / f'{filename}.pdf')
        fig.savefig(output / f'{filename}.png', dpi=280)
        plt.close(fig)

    chart('joint2_tracking', t, [
        (r'$\Delta q_2\;[{}^\circ]$', [
            (r'$q_{2,\mathrm{d}}-q_{2,0}$', np.rad2deg(tracking[:, 1] - q_initial), '--'),
            (r'$q_2-q_{2,0}$', np.rad2deg(tracking[:, 2] - q_initial), '-')]),
        (r'$\dot q_2\;[{}^\circ/\mathrm{s}]$', [
            (r'$\dot q_{2,\mathrm{d}}$', np.rad2deg(velocity_reference), '--'),
            (r'$\dot q_2$', np.rad2deg(tracking[:, 3]), '-')]),
        (r'$u_2\;[\mathrm{N\,m}]$', [(None, tracking[:, 6], '-')]),
    ])
    chart('joint_responses', joints[:, 0] - start, [
        (r'$\Delta q_i\;[{}^\circ]$',
         [(rf'$q_{i}$', np.rad2deg(q_delta[:, i - 1]), '-') for i in range(1, 8)]),
        (r'$\dot q_i\;[\mathrm{rad/s}]$',
         [(None, joints[:, 7 + i], '-') for i in range(1, 8)]),
        (r'$\tau_i\;[\mathrm{N\,m}]$',
         [(None, joints[:, 14 + i], '-') for i in range(1, 8)]),
    ])
    chart('sphere_contact', contact['sim_time_s'] - start, [
        (r'$F_{n,\max}\;[\mathrm{N}]$', [(None, contact['force_max_N'], '-')]),
        (r'$g\;[\mathrm{mm}]$', [(None, gap * 1000, '-')]),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path)
    args = parser.parse_args()
    plot(check(args.run), args.figures or args.run)


if __name__ == '__main__':
    main()
