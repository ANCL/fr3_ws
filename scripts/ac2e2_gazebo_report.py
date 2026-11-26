#!/usr/bin/env python3
"""Check paired intrinsic-reference Gazebo runs and export metrics and figures."""
import argparse
import io
import json
from pathlib import Path

import numpy as np

from ac2e2_gazebo_matrix import SETTINGS, cases
from fic1_run import INITIAL_JOINT_TOLERANCE_RAD, initial_pose_error, last_sample_time


def read_csv(path):
    raw = path.read_bytes()
    # A contact logger stopped after the analysis interval may leave a partial final line.
    complete, _, _ = raw.rpartition(b'\n')
    header, _, rows = complete.partition(b'\n')
    columns = header.decode().split(',')
    data = np.loadtxt(io.BytesIO(rows), delimiter=',')
    assert data.ndim == 2 and data.shape[1] == len(columns), path
    assert np.isfinite(data).all(), path
    return dict(zip(columns, data.T))


def load(path, mode):
    assert (path / f'{mode}_complete.txt').is_file(), path
    run = json.loads((path / f'{mode}_run_config.json').read_text())
    control = read_csv(path / f'{mode}_controller.csv')
    contact = read_csv(path / f'{mode}_contact.csv')
    absolute = control['sim_time_s']
    assert contact['sim_time_s'][0] <= absolute[0] < absolute[-1] <= contact['sim_time_s'][-1], path
    assert (np.diff(absolute) > 0).all() and control['time_s'][-1] >= run['duration'], path
    assert np.allclose(np.diff(absolute), 0.001, atol=run['physics_step']+1e-9), path
    assert initial_pose_error(path, mode) <= INITIAL_JOINT_TOLERANCE_RAD, path
    active = np.flatnonzero(control['angle_enabled'])
    assert active.size > 1000, path
    first = active[0]
    assert abs(control['time_s'][first] - run['intrinsic_activation_s']) <= 0.0011, path
    z = control['theta_effective_rad']
    kick = run['intrinsic_kick_m']
    if kick:
        assert np.sign(kick)*control['vx_mps'][first] >= 0.002, f'Missing velocity perturbation: {path}'
    np.testing.assert_allclose(z[first], np.deg2rad(run['initial_angle_deg']), atol=1e-12, err_msg=str(path))
    np.testing.assert_allclose(z, control['theta_internal_rad']+control['theta_beta_rad'],
                               atol=1e-12, err_msg=str(path))
    uf = run['fd']+run['kf']*(run['fd']-control['force_measured_N'])
    np.testing.assert_allclose(control['force_unblended_N'], uf, atol=1e-12, err_msg=str(path))
    blend = control['startup_blend']
    np.testing.assert_allclose(control['force_x_command_N'], blend*uf*np.sin(z), atol=1e-10)
    np.testing.assert_allclose(control['force_z_command_N'],
                               -(1-blend)*run['initial_preload']-blend*uf*np.cos(z), atol=1e-10)
    for axis, tangent in (('x', np.cos(z)), ('z', np.sin(z))):
        position = control[f'p{axis}_m']
        anchor = position[0]
        np.testing.assert_allclose(control[f'up{axis}'], blend*(tangent*control['bd_mps2'] -
                                   run['kv']*control[f'v{axis}_mps'] - run['kp']*(position-anchor)),
                                   atol=1e-9, err_msg=str(path))
    expected_bd = control['ddxd_mps2']+run['kv']*control['dxd_mps']+run['kp']*control['xd_m']
    np.testing.assert_allclose(control['bd_mps2'], expected_bd, atol=1e-12)
    if mode == 'ac2e2':
        assert np.max(np.abs(z)) <= np.deg2rad(run['intrinsic_sector_deg'])+1e-12, path
        if run['intrinsic_update'] == 'motion':
            pole = (run['kv']-np.sqrt(run['kv']**2-4*run['kp']))/2
            residual = (control['dxd_mps']+pole*control['xd_m'] -
                        np.cos(z)*(control['vx_mps']+pole*(control['px_m']-control['px_m'][0])) -
                        np.sin(z)*(control['vz_mps']+pole*(control['pz_m']-control['pz_m'][0])))
            expected_rate = run['ac2e2_gain']*uf/run['fd']*residual
            interior = (control['angle_enabled'] > 0) & (control['projection_active'] == 0)
            np.testing.assert_allclose(control['theta_rate_radps'][interior], expected_rate[interior],
                                       atol=1e-9, err_msg=str(path))
    return run, control, contact


def probe(negative, positive, start=0.06, stop=0.16):
    def aligned(dataset):
        run, control, contact = dataset
        time = control['time_s']-run['intrinsic_activation_s']
        force = np.interp(control['sim_time_s'], contact['sim_time_s'], contact['force_N'])
        keep = (time >= start) & (time <= stop)
        dv = np.polyfit(time[keep], control['vx_mps'][keep], 1)[0]
        acceleration = (dv+run['kv']*control['vx_mps'][keep].mean() +
                        run['kp']*(control['px_m'][keep]-control['anchor_x_m'][keep]).mean())
        return np.array((acceleration, force[keep].mean()))

    angle_change = np.deg2rad(positive[0]['initial_angle_deg']-negative[0]['initial_angle_deg'])
    return dict(zip(('G', 'Lf'), (aligned(positive)-aligned(negative))/angle_change))


def fit_rate(dataset):
    run, control, _ = dataset
    t = control['time_s']-run['intrinsic_activation_s']
    z = np.abs(control['theta_effective_rad'])
    window = (t >= 0.45) & (t < 1.15) & (z > 1e-8)
    return float(-np.polyfit(t[window], np.log(z[window]), 1)[0])


def metrics(dataset):
    run, g, c = dataset
    t = g['time_s']
    absolute = g['sim_time_s']
    injection = run['intrinsic_activation_s']
    active = g['angle_enabled'] > 0
    post = t[active]-injection
    z = np.rad2deg(g['theta_effective_rad'][active])
    force = np.interp(absolute, c['sim_time_s'], c['force_N'])
    slip = np.interp(absolute, c['sim_time_s'], c['sliding_distance_m'])
    p = g['px_m']-g['anchor_x_m']
    v = g['vx_mps']
    position_error = p-g['xd_m']
    velocity_error = v-g['dxd_mps']

    def direction(x, z, threshold):
        indices = np.flatnonzero(np.abs(x) >= threshold)
        if not len(indices):
            return None, None
        k = indices[0]
        return float(post[k]), float(np.rad2deg(np.arctan2(np.sign(x[k])*z[k], abs(x[k]))))

    def first_time(mask, times):
        indices = np.flatnonzero(mask)
        return float(times[indices[0]]) if len(indices) else None

    def summarize(mask):
        raw = (c['sim_time_s'] >= absolute[mask][0]) & (c['sim_time_s'] <= absolute[mask][-1])
        lift = raw & (c['force_min_N'] <= 0)
        return {
            'position_rms_mm': float(1000*np.sqrt(np.mean(position_error[mask]**2))),
            'velocity_rms_mmps': float(1000*np.sqrt(np.mean(velocity_error[mask]**2))),
            'force_rms_N': float(np.sqrt(np.mean((force[mask]-run['fd'])**2))),
            'feedback_rms_N': float(np.sqrt(np.mean((g['force_measured_N'][mask]-run['fd'])**2))),
            'force_command_min_N': float(g['force_unblended_N'][mask].min()),
            'force_command_max_N': float(g['force_unblended_N'][mask].max()),
            'reaction_min_N': float(c['force_min_N'][raw].min()),
            'reaction_max_N': float(c['force_max_N'][raw].max()),
            'loss_first_s': first_time(lift, c['sim_time_s']-absolute[0]),
            'stem_clearance_mm': float(1000*c['stem_clearance_min_m'][raw].min()),
            'sliding_distance_mm': float(1000*(slip[mask][-1]-slip[mask][0])),
            'peak_torque_Nm': [float(np.max(np.abs(g[f'total{i}'][mask]))) for i in range(1, 8)],
            'limited_samples': int(g['limited'][mask].sum()),
        }

    dx = p[active]-p[active][0]
    dz = g['pz_m'][active]-g['pz_m'][active][0]
    v_time, v_angle = direction(v[active], g['vz_mps'][active], 0.002)
    p_time, p_angle = direction(dx, dz, 0.0002)
    # Settling requires every sample through the end of the observation to remain in band.
    angle_peak = np.maximum.accumulate(np.abs(z)[::-1])[::-1]
    position_peak = np.maximum.accumulate(np.abs(position_error[active][::-1]))[::-1]
    force_peak = np.maximum.accumulate(np.abs(force[active][::-1]-run['fd']))[::-1]
    angle_settled = angle_peak <= 1
    position_settled = position_peak <= 0.001
    stats = {
        'startup': summarize(t <= run['startup_s']),
        'closed_loop': summarize(t > run['startup_s']),
        'active': summarize(active),
        'effective_initial_deg': float(z[0]),
        'angle_at_end_deg': float(z[-1]),
        'angle_peak_deg': float(np.max(np.abs(z))),
        'holds_1deg_s': first_time(angle_settled, post),
        'holds_0p05deg_s': first_time(angle_peak <= 0.05, post),
        'initial_position_error_mm': float(-1000*position_error[active][0]),
        'terminal_position_error_mm': float(-1000*position_error[active][-1]),
        'holds_1mm_s': first_time(position_settled, post),
        'holds_0p5N_s': first_time(force_peak <= 0.5, post),
        'holds_1deg_1mm_s': first_time(angle_settled & position_settled, post),
        'projection_samples': int(g['projection_active'][active].sum()),
        'velocity_at_enable_mmps': float(1000*v[active][0]),
        'velocity_direction_ready_s': v_time,
        'velocity_direction_deg': v_angle,
        'displacement_direction_ready_s': p_time,
        'displacement_direction_deg': p_angle,
        'estimated_G': float(g['estimated_G'][active][0]),
        'estimated_Lf': float(g['estimated_Lf'][active][0]),
        'fitted_rate_per_s': fit_rate(dataset) if abs(z[0]) >= 0.1 else None,
    }
    ac_pole = (run['kv']-np.sqrt(run['kv']**2-4*run['kp']))/2
    residual = -v[active][0]+ac_pole*(g['xd_m'][active][0]-p[active][0])
    predicted_slope = (stats['estimated_Lf']*run['ac2e2_gain']*residual *
                       g['force_unblended_N'][active][0]/run['fd'])
    if run['controller'] == 'iac2e2':
        feedback = g['force_measured_N'][active]
        integral = np.r_[0.0, np.cumsum(np.diff(post)*(feedback[1:]+feedback[:-1])/2)]
        reference_angle = 2*np.arctan(np.tan(np.deg2rad(z[0])/2)*np.exp(-run['adaptation_gain']*integral))
        stats['ideal_momentum_angle_peak_difference_deg'] = float(np.max(np.abs(z-np.rad2deg(reference_angle))))
    slope_window = (post >= 0.01) & (post <= 0.09)
    if run['intrinsic_kick_m'] and run['initial_angle_deg'] == 0:
        stats['locking_rigid_force_slope_Nps'] = float(predicted_slope) if run['controller'] == 'ac2e2' else 0.0
    stats['early_reaction_slope_Nps'] = float(np.polyfit(post[slope_window], force[active][slope_window], 1)[0])
    return stats


def relative(a, b):
    _, g, c = a
    _, baseline, reference = b
    use = g['angle_enabled'] > 0
    time = g['time_s'][use]
    fa = np.interp(g['sim_time_s'][use], c['sim_time_s'], c['force_N'])
    fb = np.interp(baseline['sim_time_s'], reference['sim_time_s'], reference['force_N'])
    diff = fa-np.interp(time, baseline['time_s'], fb)
    result = {'reaction_N_peak': float(np.max(np.abs(diff))),
              'reaction_rms_N': float(np.sqrt(np.mean(diff**2)))}
    for label, column, factor in (('position_m_peak', 'px_m', 1), ('velocity_mps_peak', 'vx_mps', 1),
                                   ('angle_deg_peak', 'theta_effective_rad', 180/np.pi)):
        difference = g[column][use]-np.interp(time, baseline['time_s'], baseline[column])
        result[label] = float(factor*np.max(np.abs(difference)))
    result['torque_Nm_peak'] = max(float(np.max(np.abs(
        g[f'tau{i}'][use]-np.interp(time, baseline['time_s'], baseline[f'tau{i}'])))) for i in range(1, 8))
    first_window = time <= time[0]+0.09
    result['reaction_early_slope_Nps'] = float(np.polyfit(time[first_window], diff[first_window], 1)[0])
    return result


def read_completed(root, stage, allow_incomplete):
    for name, mode, _ in cases(stage):
        path = root / name
        if allow_incomplete:
            if not (path / f'{mode}_complete.txt').exists():
                continue
            if (last_sample_time(path / f'{mode}_contact.csv') < last_sample_time(path / f'{mode}_controller.csv') or
                    initial_pose_error(path, mode) > INITIAL_JOINT_TOLERANCE_RAD):
                continue
        yield name, load(path, mode)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('scan', 'probes', 'paired', 'large-angle', 'tracking'))
    parser.add_argument('--root', type=Path, default=Path('results/ac2e2_iac2e2'))
    parser.add_argument('--allow-incomplete', action='store_true', help='Summarize finished runs while a batch is active')
    args = parser.parse_args()
    stage, root = args.stage, args.root
    if stage == 'scan':
        output = {}
        for name, (run, g, _) in read_completed(root, stage, args.allow_incomplete):
            idx = np.flatnonzero(g['angle_enabled'])[0]
            output[name] = {'setpoint_m': run['intrinsic_setpoint_m'], 'G': float(g['estimated_G'][idx]),
                            'Lf': float(g['estimated_Lf'][idx])}
    elif stage == 'probes':
        data = dict(read_completed(root, stage, args.allow_incomplete))
        output = {}
        for name in json.loads(SETTINGS.read_text())['setpoints_m']:
            for angle in (0.125, 0.25):
                stem = f'probes/{name}/'
                minus, plus = stem+f'{-angle:+g}', stem+f'{angle:+g}'
                if minus in data and plus in data:
                    output[plus] = {key: float(value) for key, value in probe(data[minus], data[plus]).items()}
    else:
        output, steps = {}, {}
        for name, dataset in read_completed(root, stage, args.allow_incomplete):
            output[name] = metrics(dataset)
            if stage in ('large-angle', 'tracking') or '/locking/' in name or '/measurement/' in name or name.endswith('/+0.25'):
                steps[name] = dataset
        for name, dataset in steps.items():
            mode, _, case = name.partition('/')
            base = f'fic2/{case}'
            if mode != 'fic2' and base in steps:
                output[name]['relative_to_fic2'] = relative(dataset, steps[base])
            fine = name.replace('5e-05', '2.5e-05')
            if fine != name and fine in steps:
                output[name]['relative_to_half_step'] = relative(dataset, steps[fine])
            if name.endswith('/+0.25') and '/angle/' in name:
                case_name = name.split('/')[2]
                fine = f'{mode}/measurement/{case_name}/2.5e-05/2/0_0'
                if fine in steps:
                    output[name]['relative_to_half_step'] = relative(dataset, steps[fine])
    stem = stage.replace('-', '_')
    (root / f'ac2e2_{stem}_metrics.json').write_text(json.dumps(output, indent=2)+'\n')
    print(f'{stage}: {len(output)} records written')


if __name__ == '__main__':
    main()
