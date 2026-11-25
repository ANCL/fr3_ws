#!/usr/bin/env python3
"""Check the paired experiments, then report angle and actual reaction differences."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from fic1_compare import load
from fic1_sphere_verify import verify
from iac1_verify import max_abs


CASES = {'ac1e2_0deg': ('ac1e2', 0), 'ac1e2_20deg': ('ac1e2', -20),
         'iac1e2_0deg': ('iac1e2', 0), 'iac1e2_20deg': ('iac1e2', -20),
         'fic1_0deg': ('fic1', 0)}
STEPS = {'gazebo': 0.00005, 'half_step': 0.000025}
ODE_LIMITS = {'position_m': 0.001, 'velocity_mps': 0.005, 'reaction_N': 0.5, 'angle_deg': 1}


def angle_rad(g, mode):
    if mode == 'fic1':
        return np.zeros(len(g))
    return g['bar_theta_rad' if mode == 'iac1e2' else 'hat_theta_rad']


def at(t, g, column):
    return np.interp(t, g['time_s'], g[column])


def angles(t, angle):
    good = np.logical_and.accumulate((np.abs(angle) <= 1)[::-1])[::-1]
    return {'at_deg': dict(zip(('0.25', '1', '2'), np.interp([0.25, 1, 2], t, angle).tolist())),
            'one_degree_s': float(t[good][0]) if np.any(good) else None,
            'max_magnitude_deg': max_abs(angle), 'positive_overshoot_deg': float(max(0, angle.max())),
            'peak_magnitude_time_s': float(t[np.argmax(np.abs(angle))]),
            'sector_edge_samples': int(np.count_nonzero(np.abs(angle) >= 20.5-1e-8))}


def calibration(root):
    rates = {}
    for mode in ('iac1e2', 'ac1e2'):
        run = root / 'calibration_final' / mode
        g = load(run / f'{mode}_controller.csv')
        config = json.loads((run / f'{mode}_run_config.json').read_text())
        assert config['initial_angle_deg'] == -1 and config['stationary_reference']
        assert np.all(g['pdx_m'] == 0.45) and np.all(g['vdx_mps'] == 0)
        t = g['time_s']
        fit = (t >= 2.5) & (t <= 3.5)
        angle = angle_rad(g, mode)
        injection = np.flatnonzero(t >= 2)[0]
        assert max_abs(angle[:injection]) < 1e-12 and abs(np.rad2deg(angle[injection])+1) < 1e-12
        assert len(t) == 36001 and np.all(angle[fit] < 0)
        rates[mode] = float(-np.polyfit(t[fit], np.log(-angle[fit]), 1)[0])
    inertia = float(g['tangent_inertia_kg'][0])
    ideal = 0.2 * config['fd']
    nu = 11 + np.sqrt(96)
    gain = config['ac1e2_gain']
    analytic = inertia * ideal * (nu - ideal) / config['fd']
    assert abs(gain/analytic-1) < 0.001
    return {'tangent_inertia_kg': inertia, 'analytic_ac1e2_gain': analytic,
            'calibrated_ac1e2_gain': gain, 'ideal_decay_per_s': ideal,
            'perturbation_time_s': 2, 'perturbation_deg': -1,
            'fit_window_s': [2.5, 3.5], 'decay_per_s': rates,
            'relative_rate_difference': abs(rates['ac1e2']/rates['iac1e2']-1)}


def check_run(run, mode, initial, step, ode, ref, gain, q_initial):
    config = json.loads((run / f'{mode}_run_config.json').read_text())
    assert config['controller'] == mode and config['physics_step'] == step
    assert not config['stationary_reference'] and config['control_rate'] == 1000
    for key in ('initial_angle_deg', 'kp', 'kv', 'kf', 'fd', 'initial_normal_force', 'startup_s', 'duration'):
        assert config[key] == ref[key], key
    for key, value in ref['tool'].items():
        assert abs(config['tool'][key]-value) < 1e-12, key
    assert config['q_initial'] == q_initial
    if mode == 'ac1e2':
        assert config['ac1e2_gain'] == ref['ac1e2_gain'] == gain
    g, contact = (load(run / f'{mode}_{kind}.csv') for kind in ('controller', 'contact'))
    t, stamp = g['time_s'], g['sim_time_s']
    tc = contact['sim_time_s'] - stamp[0]
    measured = g['force_measured_N']
    force = np.interp(stamp, contact['sim_time_s'], contact['force_N'])
    angle = angle_rad(g, mode)
    s = np.clip(t, 0, 1)
    blend = s**3 * (10+s*(-15+6*s))
    fd, preload = config['fd'], config['initial_normal_force']
    uf = fd + config['kf']*(fd-measured)
    pre = (1-blend)*preload
    assert np.allclose(np.diff(t), 0.001, atol=1e-10, rtol=0)
    assert np.array_equal(measured, g['wrench_z']) and abs(measured[0]-preload) < 0.25
    assert abs(angle[0]-np.deg2rad(initial)) < 1e-12
    assert np.all(np.abs(angle) <= np.deg2rad(20.5)+1e-12)
    assert max_abs(g['startup_blend']-blend) < 1e-12
    assert max_abs(g['force_unblended_N']-uf) < 1e-12
    assert max_abs(g['force_command_N']-pre-blend*uf) < 1e-12
    assert max_abs(g['force_x_command_N']-blend*uf*np.sin(angle)) < 1e-11
    assert max_abs(g['force_z_command_N']+pre+blend*uf*np.cos(angle)) < 1e-11
    if mode == 'ac1e2':
        lam = 11-np.sqrt(96)
        rx = g['vdx_mps']-g['vx_mps'] + lam*(g['pdx_m']-g['px_m'])
        rz = g['vdz_mps']-g['vz_mps'] + lam*(g['pdz_m']-g['pz_m'])
        rate = gain*(uf/fd)*(np.cos(angle)*rx + np.sin(angle)*rz)
        sector = np.deg2rad(20.5)
        rate[((angle >= sector) & (rate > 0)) | ((angle <= -sector) & (rate < 0))] = 0
        assert max_abs(rate-g['hat_rate_radps']) < 1e-11
        assert max_abs(angle[1:]-np.clip(angle[:-1]+rate[:-1]*np.diff(t), -sector, sector)) < 1e-12
        assert rate[0] > 0
    if mode == 'iac1e2':
        assert max_abs(g['hat_theta_rad']+g['beta_rad']-angle) < 1e-12
    geometry = verify(run, mode, min_force=0, max_force=None, posture_after_s=2)
    for col in ('pdx_m', 'pdz_m', 'vdx_mps', 'vdz_mps'):
        assert max_abs(g[col]-at(t, ode, col)) < 1e-7
    assert abs(g['px_m'][0]-0.45) < 1e-5 and abs(ode['angle_rad'][0]-angle[0]) < 1e-12
    assert ode['time_s'][0] == 0 and ode['time_s'][-1] == 36
    p_error = np.hypot(*(g[col]-at(t, ode, col) for col in ('px_m', 'pz_m')))
    v_error = np.hypot(*(g[col]-at(t, ode, col) for col in ('vx_mps', 'vz_mps')))
    angle_deg = np.rad2deg(angle)
    angle_error = angle_deg-np.rad2deg(at(t, ode, 'angle_rad'))

    def force_error(mask):
        target = at(tc[mask], ode, 'force_N')
        return max(max_abs(contact[col][mask]-target) for col in ('force_min_N', 'force_max_N'))

    full = {'position_m': max_abs(p_error), 'velocity_mps': max_abs(v_error),
            'reaction_N': force_error((tc >= 0) & (tc <= t[-1])), 'angle_deg': max_abs(angle_error)}
    settled = {'position_m': max_abs(p_error[t >= 8]), 'velocity_mps': max_abs(v_error[t >= 8]),
               'reaction_N': force_error((tc >= 2) & (tc <= t[-1])), 'angle_deg': max_abs(angle_error[t >= 2])}
    comparison = {'full': full, 'after_startup': settled}
    comparison['passed'] = all(settled[key] < limit for key, limit in ODE_LIMITS.items())
    comparison['active_joint_max_differences'] = {f'{col}{i}': max_abs(g[f'{col}{i}']-at(t, ode, f'{col}{i}'))
                                                  for col in ('q', 'dq', 'total') for i in (2, 4)}
    return {'geometry': geometry, 'ode_comparison': comparison, 'angles': angles(t, angle_deg)}, (g, force, angle_deg)


def force_difference(t, delta):
    return {name: {'peak_N': max_abs(delta[mask]), 'rms_N': float(np.sqrt(np.mean(delta[mask]**2)))}
            for name, mask in {'full': t >= 0, 'first_second': t < 1, 'after_first_second': t >= 1}.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    args = parser.parse_args()
    root = args.root
    cal = calibration(root)
    assert cal['relative_rate_difference'] < 0.1, cal
    report = {'calibration': cal, 'ode_limits': ODE_LIMITS, 'cases': {}, 'relative_reaction': {}}
    data = {}
    ode_data = {}
    paths = [p for mode in ('ac1e2', 'iac1e2') for p in (root/'calibration_final'/mode).glob('*.csv')]
    q_initial = json.loads((root/'iac1e2_0deg/gazebo/iac1e2_run_config.json').read_text())['q_initial']
    for case, (mode, initial) in CASES.items():
        ref = root / case / 'ode'
        ode_csv = ref / f'{mode}_ode.csv'
        ode_json = ref / f'{mode}_ode_validation.json'
        validation = json.loads(ode_json.read_text())
        assert validation['checks']['passed'] and validation['config']['axes'] == 7
        ode = ode_data[case] = load(ode_csv)
        report['cases'][case] = {'matlab': {**validation['checks'], 'config': validation['config'], 'angles': angles(
            ode['time_s'], np.rad2deg(ode['angle_rad']))}}
        paths.extend((ode_csv, ode_json))
        for name, step in STEPS.items():
            run = root / case / name
            report['cases'][case][name], data[case, name] = check_run(
                run, mode, initial, step, ode, validation['config'], cal['calibrated_ac1e2_gain'], q_initial)
            paths.extend(run / f'{mode}_{name}' for name in (
                'controller.csv', 'contact.csv', 'run_config.json', 'loaded_model.urdf'))
        g, f, a = data[case, 'gazebo']
        h, fh, ah = data[case, 'half_step']
        t = g['time_s']
        p = max_abs(np.hypot(*(g[col]-at(t, h, col) for col in ('px_m', 'pz_m'))))
        angle = max_abs(a-np.interp(t, h['time_s'], ah))
        force = f-np.interp(t, h['time_s'], fh)
        report['cases'][case]['half_step_difference'] = {
            'position_m': p, 'angle_deg': angle, 'reaction': force_difference(t, force),
            'passed': p < 1e-4 and angle < 0.1}
    for name in STEPS:
        report['relative_reaction'][name] = {}
        base, base_force, _ = data['fic1_0deg', name]
        for case in ('ac1e2_0deg', 'iac1e2_0deg'):
            g, force, _ = data[case, name]
            t = g['time_s']
            report['relative_reaction'][name][case] = force_difference(
                t, force-np.interp(t, base['time_s'], base_force))
    base = ode_data['fic1_0deg']
    report['relative_reaction']['matlab'] = {
        case: force_difference(ode_data[case]['time_s'], ode_data[case]['force_N']-base['force_N'])
        for case in ('ac1e2_0deg', 'iac1e2_0deg')}
    report['sha256'] = {}
    for path in sorted(paths):
        with path.open('rb') as stream:
            report['sha256'][str(path.relative_to(root))] = hashlib.file_digest(stream, 'sha256').hexdigest()
    report['passed'] = all(case['half_step_difference']['passed'] and all(
        case[step]['geometry']['passed'] and case[step]['ode_comparison']['passed'] for step in STEPS)
        for case in report['cases'].values())
    (root / 'comparison.json').write_text(json.dumps(report, indent=2)+'\n')
    print(f"Paired validation {'passed' if report['passed'] else 'failed'}: {root / 'comparison.json'}")
    assert report['passed']


if __name__ == '__main__':
    main()
