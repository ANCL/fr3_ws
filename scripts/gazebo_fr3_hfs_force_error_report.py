#!/usr/bin/env python3
"""Compare paired HFS force-estimate error runs using analytical contact as reference."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from gazebo_fr3_hfs_cartesian_force_report import PHASES, chart
from gazebo_fr3_hfs_force_error_profiles import RUNS

PHASES = [*PHASES, 'x_tracking_limit', 'x_speed_limit', 'angle_limit',
          'acceleration_limit', 'wrench_limit']
PHASES[2] = 'force_control'
COLORS = ('k-', 'b--', 'm-.', 'g:', 'r-')
LABELS = (r'$\mathrm{Baseline}$', r'$\mathrm{Tare\ bias}$', r'$\mathrm{Bias}$',
          r'$\mathrm{Drift}$', r'$\mathrm{Fluctuation}$')
WINDOW = {'force': (2.75, 4.0), 'iac1': (5.0, 35.0)}


def csv(path):
    with path.open() as stream:
        lines = stream.readlines()
    if not lines[-1].endswith('\n'):
        lines.pop()
    data = np.genfromtxt(lines, delimiter=',', names=True)
    assert data.size > 1 and all(np.isfinite(data[field]).all() for field in data.dtype.names), path
    return data


def rms(value):
    return float(np.sqrt(np.mean(value**2)))


def model_key(directory, case):
    model = ET.parse(directory / 'fr3_hfs.urdf')
    assert model.findtext('ros2_control/hardware/plugin') == 'fr3_hmfc/HfsHardware'
    hardware = model.find('ros2_control/hardware')
    profile = hardware.find("param[@name='force_error_profile']")
    assert (profile is None) == (case == 'baseline'), directory
    if profile is not None:
        assert Path(profile.text).name == f'{case}.txt'
        hardware.remove(profile)
    for tag in ('output_file', 'model_urdf', 'parameters'):
        for node in model.findall(f'.//plugin/{tag}'):
            node.text = Path(node.text).name
    return (ET.tostring(model.getroot()), (directory / 'fr3_hfs_controllers.yaml').read_bytes(),
            (directory / 'fr3_hfs.world.sdf').read_bytes())


def time_origin(tracking, contact, controller, stop):
    live = tracking['phase'] < 3
    stamped = live & (tracking['sim_time_s'] > 0)
    offsets = tracking['sim_time_s'][stamped] - tracking['elapsed_s'][stamped]
    clock_origin = float(np.median(offsets)) if len(offsets) else None
    clock_error = (float(np.max(np.abs(offsets - clock_origin))) if len(offsets) else None)
    if stamped.sum() >= 0.9 * live.sum() and clock_error < 0.01:
        return clock_origin, clock_error, 'ros_clock'

    # Clock delivery can lag telemetry. Align the first contact motion using the tool geometry.
    first_motion = live & (tracking['elapsed_s'] <= 1.0)
    t = tracking['elapsed_s'][first_motion]
    z = tracking['z_m'][first_motion]
    ct = contact['sim_time_s']
    physical_z = contact['pz_m']
    if controller == 'force':
        flange_z = contact['flange_z_m']
        physical_z = flange_z + (physical_z - flange_z) * (0.1034/0.1785)
    assert len(t) >= 20 and np.ptp(z) > 1e-5, 'Insufficient early motion for timestamp alignment'
    start, end = 0.0, ct[-1] - stop
    for count in (500, 101, 101):
        candidates = np.linspace(start, end, count)
        losses = [rms(np.interp(t + delta, ct, physical_z) - z) for delta in candidates]
        best = int(np.argmin(losses))
        start, end = candidates[max(best-1, 0)], candidates[min(best+1, count-1)]
    assert losses[best] < 0.0005, f'Could not align force logs by tool motion: {losses[best]} m'
    return float(candidates[best]), clock_error, 'tool_position'


def read_run(directory, controller):
    tracking = csv(directory / 'tracking.csv')
    contact = csv(directory / 'contact.csv')
    joints = csv(directory / 'joint_states.csv')
    live = tracking['phase'] < 3
    terminal = tracking[~live]
    assert len(terminal) and not live[-1], directory
    command = np.column_stack([tracking[f'command_{i}_Nm'] for i in range(1, 8)])
    assert np.all(command[-1] == 0), directory
    stop = float(terminal['elapsed_s'][0])
    origin, clock_error, alignment = time_origin(tracking, contact, controller, stop)
    ct = contact['sim_time_s'] - origin
    jt = joints['sim_time_s'] - origin
    assert ct[0] <= 0.002 and 0 < stop < ct[-1] and jt[0] < stop, directory
    t = tracking['elapsed_s'][live]
    assert np.all(np.diff(t) > 0)
    phase = tracking['phase'].astype(int)
    lo, hi = WINDOW[controller]
    in_window = (ct >= lo) & (ct <= min(hi, stop))
    feedback_window = (t >= lo) & (t <= hi)
    true = contact['force_N'][in_window]
    ref = np.interp(ct[in_window], t, tracking['reference_N'][live])
    if directory.name == 'baseline':
        profile = np.zeros(len(true))
    else:
        profile_path = directory.parents[1] / 'profiles' / f'{directory.name}.txt'
        samples = np.loadtxt(profile_path, ndmin=2)
        profile = np.interp(ct[in_window], samples[:, 0], samples[:, 1])
    during = (ct >= 0) & (ct <= stop)
    observed = tracking[live]
    result = {
        'phase_sequence': [PHASES[k] for k in phase[np.r_[True, phase[1:] != phase[:-1]]]],
        'terminal_time_s': stop,
        'comparison_window_s': [lo, hi],
        'window_complete': bool(stop >= hi and ct[-1] >= hi),
        'alignment': alignment,
        'clock_alignment_max_s': clock_error,
        'tare_feedback_mean_N': float(np.mean(tracking['feedback_N'][phase == 0])),
        'tare_feedback_median_N': float(np.median(tracking['feedback_N'][phase == 0])),
        'peak_normal_N': float(np.max(contact['force_max_N'][during])),
        'normal_mean_N': float(np.mean(true)) if len(true) else None,
        'normal_std_N': float(np.std(true)) if len(true) else None,
        'normal_rmse_N': rms(true - ref) if len(true) else None,
        'normal_min_N': float(np.min(contact['force_min_N'][in_window])) if len(true) else None,
        'profile_mean_N': float(np.mean(profile)) if len(profile) else None,
        'profile_std_N': float(np.std(profile)) if len(profile) else None,
        'feedback_mean_N': (float(np.mean(observed['feedback_N'][feedback_window]))
                            if feedback_window.any() else None),
        'maximum_joint_command_Nm': np.max(np.abs(command), axis=0).tolist(),
    }
    if controller == 'iac1' and np.any(phase == 2):
        active = tracking[phase == 2]
        result.update(
            x_rmse_mm=1e3*rms(active['x_m']-active['x_ref_m']),
            z_rmse_mm=1e3*rms(active['z_m']-active['z_ref_m']),
            x_travel_mm=1e3*float(active['x_m'][-1]-active['x_m'][0]),
            final_estimate_deg=float(np.rad2deg(active['estimate_rad'][-1])),
        )
    shown_contact = (ct >= 0) & (ct <= stop + 0.2)
    shown_joints = (jt >= 0) & (jt <= stop + 0.2)
    return result, (observed, ct[shown_contact], contact['force_N'][shown_contact],
                    jt[shown_joints], joints[shown_joints])


def plots(output, controller, traces):
    output.mkdir(parents=True, exist_ok=True)

    def curves(field, scale=1.0, offset=False):
        return [(record['elapsed_s'], (record[field] - (record[field][0] if offset else 0))*scale,
                 style, name) for (record, *_), style, name in zip(traces, COLORS, LABELS)]

    chart(output, 'force', [
        (r'$F_z\;[\mathrm{N}]$', [(ct, f, style, name) for (_, ct, f, *_), style, name
                                   in zip(traces, COLORS, LABELS)]),
        (r'$\widehat{F}\;[\mathrm{N}]$', curves('feedback_N')),
        (r'$u_z\;[\mathrm{N}]$', curves('compression_N')),
    ], legend_columns=2)
    panels = [(r'$\Delta x\;[\mathrm{mm}]$', curves('x_m', 1e3, offset=True)),
              (r'$\Delta z\;[\mathrm{mm}]$', curves('z_m', 1e3, offset=True)),
              (r'$v_z\;[\mathrm{mm/s}]$', curves('vz_m_s', 1e3))]
    if controller == 'iac1':
        panels += [(r'$v_x\;[\mathrm{mm/s}]$', curves('vx_m_s', 1e3)),
                   (r'$\hat{\theta}\;[\mathrm{deg}]$', curves('estimate_rad', 180/np.pi)),
                   (r'$u_x\;[\mathrm{N}]$', curves('wrench_x_N'))]
    chart(output, 'motion', panels, legend_columns=2)
    for field, quantity, unit in [('q', 'q', 'rad'), ('dq', r'\dot q', 'rad/s'),
                                  ('effort', r'\tau', r'N\,m')]:
        panels = [(f'${quantity}_{i}\\;[\\mathrm{{{unit}}}]$',
                   [(jt[::4], joints[f'{field}_{i}'][::4], style, name) for (_, _, _, jt, joints), style, name
                    in zip(traces, COLORS, LABELS)]) for i in range(1, 8)]
        chart(output, f'joint-{field}', panels, legend_columns=2)


def analyze(root):
    result = {}
    calibration = json.loads((root / 'profiles/calibration.json').read_text())
    for controller in WINDOW:
        model = model_key(root / controller / 'baseline', 'baseline')
        runs, traces = {}, []
        for name in RUNS:
            directory = root / controller / name
            assert model_key(directory, name) == model, directory
            runs[name], trace = read_run(directory, controller)
            expected_tare = calibration['tare_bias_N'] if name == 'tare_bias' else 0.0
            if controller == 'iac1':
                expected_tare = abs(expected_tare)
            assert abs(runs[name]['tare_feedback_mean_N'] - expected_tare) < 0.01, (
                f'{directory}: unexpected feedback during tare')
            traces.append(trace)
        assert runs['baseline']['phase_sequence'][-1] == 'complete', controller
        result[controller] = runs
        plots(root / controller / 'figures', controller, traces)
    (root / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    analyze(parser.parse_args().output)
