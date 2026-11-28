#!/usr/bin/env python3
"""Compare HFS with the Run 12 MCAP against the same 10 N reference."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from gazebo_fr3_hfs_cartesian_force_report import JOINTS, PHASES, TRACKING, chart, plt

TARGET, DURATION, RAMP = 10.0, 6.0, 0.1
INITIAL_STATE = (Path(__file__).resolve().parents[1] /
                 'src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json')


def read_run12(mcap, initial):
    assert hashlib.sha256(mcap.read_bytes()).hexdigest() == initial['source_sha256']
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(mcap), storage_id='mcap'), ConverterOptions('', ''))
    tracking, joints = [], []
    epoch = None
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if epoch is None:
            epoch = stamp
        if topic == TRACKING:
            tracking.append([(stamp - epoch) * 1e-9,
                             *deserialize_message(data, Float64MultiArray).data])
        elif topic == '/joint_states':
            sample = deserialize_message(data, JointState)
            if not sample.velocity:
                continue
            header = sample.header.stamp.sec * 10**9 + sample.header.stamp.nanosec
            joints.append([(header - epoch) * 1e-9,
                           *[sample.position[sample.name.index(name)] for name in JOINTS],
                           *[sample.velocity[sample.name.index(name)] for name in JOINTS]])
    data = np.asarray(tracking)
    assert data.shape == (457, 18) and len(joints) == 3872, 'Unexpected Run 12 telemetry layout'
    wall, elapsed, target, reference, measured, command, x, z, phase = data[:, :9].T
    speed, limit = data[:, 16:18].T
    steady = (phase == 0) | (phase == 2)
    activation = np.median(wall[steady] - elapsed[steady])
    joints = np.array(joints)
    pre = joints[(joints[:, 0] >= activation - initial['sample_window_before_activation_s']) &
                 (joints[:, 0] < activation)]
    assert len(pre) == initial['sample_count'] and np.max(abs(pre[:, 8:])) < 0.003
    np.testing.assert_array_equal(np.median(pre[:, 1:8], axis=0), initial['q_initial_rad'])
    return dict(elapsed=elapsed, target=target, reference=reference, measured=measured,
                command=command, x=x, z=z, phase=phase, speed=speed, limit=limit)


def force_metrics(trace):
    t, target, ref, force, phase = (trace[key] for key in
                                    ('elapsed', 'target', 'reference', 'measured', 'phase'))
    assert np.all(target == TARGET)
    running = phase == 2
    plateau = np.flatnonzero(running & np.isclose(ref, TARGET, rtol=0, atol=1e-9))
    assert len(plateau), 'The run stopped before reaching the 10 N plateau'
    rising = running & (t < t[plateau[0]]) & (ref > 0.01) & (ref < TARGET-0.01)
    assert np.count_nonzero(rising) >= 3, 'Insufficient rise samples to align the force reference'
    # Invert the cubic rise even when the run stops before its scheduled unload.
    fraction = 0.5 - np.sin(np.arcsin(1 - 2 * ref[rising] / TARGET) / 3)
    starts = t[rising] - RAMP * fraction
    start = float(np.median(starts))
    end = start + DURATION
    np.testing.assert_allclose(starts, start, rtol=0, atol=5e-6)
    expected = np.clip(np.minimum(t - start, end - t) / RAMP, 0, 1)
    ref_error = ref[running] - TARGET * expected[running]**2 * (3 - 2 * expected[running])
    assert np.max(np.abs(ref_error)) < 0.005
    hold_end = end - RAMP
    first_force = np.flatnonzero(running & (force >= 0.5))[0]
    terminal = np.flatnonzero(phase >= 3)[0]
    return {
        'force_start_s': start,
        'planned_hold_s': [start + RAMP, hold_end],
        'observed_hold_duration_s': min(t[terminal], hold_end) - (start + RAMP),
        'force_telemetry_median_interval_s': float(np.median(np.diff(t[running]))),
        'peak_feedback_N': float(np.max(force[running])),
        'peak_feedback_overshoot_N': max(0.0, float(np.max(force[running]) - TARGET)),
        'first_feedback_above_0p5_N_s': float(t[first_force]),
        'min_feedback_after_crossing_before_unload_N': float(np.min(force[
            running & (t >= t[first_force]) & (t < hold_end)])),
        'max_abs_tool_speed_during_force_control_m_s': float(np.max(abs(trace['speed'][running]))),
        'speed_limit_m_s': float(trace['limit'][0]),
        'terminal_phase': PHASES[int(phase[terminal])],
        'terminal_s': float(t[terminal]),
        'feedback_at_termination_N': float(force[terminal]),
        'terminal_x_displacement_m_from_first_sample': float(trace['x'][terminal] - trace['x'][0]),
        'terminal_z_displacement_m_from_first_sample': float(trace['z'][terminal] - trace['z'][0]),
    }


def steady_metrics(t, force, window, max_gap):
    start, end = window
    inside = (t >= start) & (t <= end)
    assert np.max(np.diff(np.r_[start, t[inside], end])) <= max_gap
    values = force[inside]
    error = values - TARGET
    return {
        'force_range_N': [float(values.min()), float(values.max())],
        'mean_error_N': float(np.mean(error)),
        'rmse_N': float(np.sqrt(np.mean(error**2))),
        'samples': int(len(values)),
    }


def contact_metrics(run, trace, simulated, initial, steady_window):
    robot = ET.parse(run / 'fr3_hfs.urdf')
    control = robot.find('ros2_control')
    assert control.findtext('hardware/plugin') == 'fr3_hmfc/HfsHardware'
    actual_pose = [float(control.findtext(f"joint[@name='{name}']/state_interface"
                                          "[@name='position']/param[@name='initial_value']"))
                   for name in JOINTS]
    np.testing.assert_array_equal(actual_pose, initial['q_initial_rad'])
    contact = robot.find('.//plugin[@name="fr3_hmfc::Fic1Contact"]')
    height = float(contact.findtext('plane_z'))
    np.testing.assert_allclose(height, initial['table_height_m'], rtol=0, atol=1e-12)
    lines = (run / 'contact.csv').read_text().splitlines(keepends=True)
    physics = np.genfromtxt(lines if lines[-1].endswith('\n') else lines[:-1],
                           delimiter=',', names=True)
    active = (trace['phase'] == 0) | (trace['phase'] == 2)
    activation = np.median(trace['bag_sim_time_s'][active] - trace['elapsed'][active])
    t = physics['sim_time_s'] - activation
    gap = physics['contact_z_m'] - height
    limit = min(simulated['planned_hold_s'][1], simulated['terminal_s'])
    first = np.flatnonzero((t >= 0) & (physics['force_max_N'] > 0.01))[0]
    assert t[first] >= simulated['force_start_s']
    after_impact = (t > t[first]) & (t < limit)
    impact = np.flatnonzero((t >= t[first]) & (t < limit))
    peak = impact[np.argmax(physics['force_max_N'][impact])]
    up = peak + np.flatnonzero(physics['vz_mps'][peak:] > 0)[0]
    down = up + np.flatnonzero(physics['vz_mps'][up:] <= 0)[0]
    initial_gap = float(np.interp(0, t, gap))
    np.testing.assert_allclose(initial_gap, 0.0001, rtol=0, atol=1e-7)
    return {
        'initial_gap_m': initial_gap,
        'first_contact_s': float(t[first]),
        'peak_normal_force_N': float(physics['force_max_N'][peak]),
        'minimum_force_after_first_interval_before_unload_N': float(physics['force_min_N'][after_impact].min()),
        'impact_minimum_gap_m': float(min(gap[first:down+1])),
        'first_rebound_maximum_gap_m': float(max(gap[up:down+1])),
        'first_rebound_peak_upward_speed_m_s': float(max(physics['vz_mps'][up:down+1])),
        'maximum_gap_after_first_interval_before_unload_m': float(np.max(gap[after_impact])),
        'zero_force_intervals_after_first_interval_before_unload': int(np.count_nonzero(
            physics['force_min_N'][after_impact] == 0)),
        'steady': steady_metrics(t - simulated['force_start_s'], physics['force_N'],
                                 steady_window, max_gap=0.0011),
    }, (t, physics, gap)


def plot_comparison(run, real, sim, results, contact):
    figure_dir = run / 'figures'
    figure_dir.mkdir(exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    mask_real = real['phase'] == 2
    mask_sim = sim['phase'] == 2
    tr = real['elapsed'][mask_real] - results['real']['force_start_s']
    ts = sim['elapsed'][mask_sim] - results['simulation']['force_start_s']
    t, physics, gap = contact
    ct = t - results['simulation']['force_start_s']
    window = (ct >= 0) & (t <= results['simulation']['terminal_s'])
    curves = [(tr, real['reference'][mask_real], 'k--', r'$F_{\mathrm{ref}}$'),
              (tr, real['measured'][mask_real], 'C1-', r'$\hat F_{\mathrm{FR3}}$'),
              (ts, sim['measured'][mask_sim], 'C0-', r'$\hat F_{\mathrm{HFS}}$'),
              (ct[window], physics['force_max_N'][window], 'C2-', r'$F_{n,\max}$')]
    chart(figure_dir, 'run12_comparison', [
        (r'$F\;[\mathrm{N}]$', curves),
        (r'$F_{\mathrm{cmd}}\;[\mathrm{N}]$', [
            (tr, real['command'][mask_real], 'C1-', r'$\mathrm{FR3}$'),
            (ts, sim['command'][mask_sim], 'C0-', r'$\mathrm{HFS}$')]),
        (r'$\Delta x_{\rm EE}\;[\mathrm{mm}]$', [
            (tr, 1e3 * (real['x'][mask_real] - real['x'][0]), 'C1-', r'$\mathrm{FR3}$'),
            (ts, 1e3 * (sim['x'][mask_sim] - sim['x'][0]), 'C0-', r'$\mathrm{HFS}$')]),
    ])
    near = (ct >= 0) & (ct <= 0.2)
    chart(figure_dir, 'run12_impact', [
        (r'$F\;[\mathrm{N}]$', [
            (clock[clock <= 0.2], series[clock <= 0.2], style, label)
            for clock, series, style, label in curves]),
        (r'$g\;[\mathrm{\mu m}]$', [(ct[near], 1e6 * gap[near], 'C2-', None),
                                   (ct[near], np.zeros_like(ct[near]), 'k--', None)]),
        (r'$v_{z}\;[\mathrm{mm/s}]$', [
            (ct[near], 1e3 * physics['vz_mps'][near], 'C2-', r'$v_{\mathrm{sphere}}$'),
            (tr[tr <= 0.2], 1e3 * real['speed'][mask_real][tr <= 0.2], 'C1.-', r'$v_{\mathrm{FR3,EE}}$')]),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='HFS output directory after running the force report script')
    parser.add_argument('mcap', type=Path, help='Original Run 12 MCAP')
    parser.add_argument('--simulation-initial', type=Path, default=INITIAL_STATE,
                        help='Initial-state JSON used for the simulated run')
    args = parser.parse_args()
    initial = json.loads(INITIAL_STATE.read_text())
    real = read_run12(args.mcap, initial)
    sim_initial = json.loads(args.simulation_initial.read_text())
    csv = np.genfromtxt(args.run / 'force_tracking.csv', delimiter=',', names=True)
    fields = {'elapsed': 'controller_elapsed_s', 'target': 'target_N', 'reference': 'reference_N',
              'measured': 'measured_N', 'command': 'command_N', 'speed': 'ee_vz_mps',
              'limit': 'max_vertical_speed_mps', 'phase': 'phase', 'bag_sim_time_s': 'bag_sim_time_s',
              'x': 'ee_x_m', 'z': 'ee_z_m'}
    sim = {key: csv[name] for key, name in fields.items()}
    result = {'real': force_metrics(real), 'simulation': force_metrics(sim)}
    end = min(row['observed_hold_duration_s'] + RAMP for row in result.values())
    end = np.floor(end * 10) / 10
    steady_window = [float(end - 2), float(end)]
    assert steady_window[0] >= RAMP
    for name, trace in [('real', real), ('simulation', sim)]:
        running = trace['phase'] == 2
        t = trace['elapsed'][running] - result[name]['force_start_s']
        result[name]['steady'] = steady_metrics(t, trace['measured'][running], steady_window, max_gap=0.025)
    result['steady_window_after_force_start_s'] = steady_window
    result['analytic_contact'], contact = contact_metrics(
        args.run, sim, result['simulation'], sim_initial, steady_window)
    plot_comparison(args.run, real, sim, result, contact)
    output = json.dumps(result, indent=2) + '\n'
    (args.run / 'run12_comparison.json').write_text(output)
    print(output, end='')


if __name__ == '__main__':
    main()
