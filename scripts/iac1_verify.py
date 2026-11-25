#!/usr/bin/env python3
"""Check loaded FR3 IAC1 against a fresh MATLAB ODE and a finer Gazebo step."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from fic1_compare import load
from fic1_sphere_verify import verify


def max_abs(values):
    return float(np.max(np.abs(values)))


def settling_time(t, angle):
    outside = np.flatnonzero(np.abs(angle) >= 1)
    return float(t[outside[-1] + 1]) if outside[-1] + 1 < len(t) else None


def compare(g, c, ode, height_offset, *, kf=0, gamma=0.2, fd=10):
    t, stamp, to = g['time_s'], g['sim_time_s'], ode['time_s']
    assert to[0] == 0 and to[-1] == 36 and np.all(np.diff(to) > 0)
    assert abs(g['bar_theta_rad'][0] - ode['bar_theta_rad'][0]) < 1e-12
    assert abs(g['bar_theta_rad'][0] + np.pi/9) < 1e-12
    for col in ('pdx_m', 'pdz_m', 'vdx_mps', 'vdz_mps'):
        # The time-grid interpolation allowance covers the 2 ms ODE export.
        assert max_abs(g[col] - np.interp(t, to, ode[col]) -
                       (height_offset if col == 'pdz_m' else 0)) < 1e-7
    position = np.hypot(g['px_m'] - np.interp(t, to, ode['px_m']),
                        g['pz_m'] - height_offset - np.interp(t, to, ode['pz_m']))
    velocity = np.hypot(*(g[col] - np.interp(t, to, ode[col]) for col in ('vx_mps', 'vz_mps')))
    angle = np.rad2deg(g['bar_theta_rad'])
    ode_angle = np.rad2deg(ode['bar_theta_rad'])
    angle_difference = angle - np.interp(t, to, ode_angle)
    tc = c['sim_time_s'] - stamp[0]
    def force_difference(mask):
        ref = np.interp(tc[mask], to, ode['force_N'])
        return max(max_abs(c[col][mask] - ref) for col in ('force_min_N', 'force_max_N'))
    measured = np.interp(stamp, c['sim_time_s'], c['force_N'])
    # Compare with the effective-angle dynamics derived from the plant.
    rate = -gamma * measured * np.sin(g['bar_theta_rad'])
    integral = np.r_[0, np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(t))]
    smooth = np.clip(t, 0, 1)
    blend = smooth**3 * (10 + smooth * (-15 + 6*smooth))
    config_force = g['force_command_N'][0]
    active_force = blend*(fd+kf*(fd-g['force_measured_N']))
    combined = {
        'all_position_difference_m': max_abs(position),
        'after_8s_position_difference_m': max_abs(position[t >= 8]),
        'all_velocity_difference_mps': max_abs(velocity),
        'after_8s_velocity_difference_mps': max_abs(velocity[t >= 8]),
        'all_force_difference_N': force_difference((tc >= 0) & (tc <= t[-1])),
        'after_2s_force_difference_N': force_difference((tc >= 2) & (tc <= t[-1])),
        'all_angle_difference_deg': max_abs(angle_difference),
        'after_2s_angle_difference_deg': max_abs(angle_difference[t >= 2]),
        'angle_max_magnitude_deg': max_abs(angle),
        'final_angle_deg': float(angle[-1]),
        'within_one_deg_from_s': settling_time(t, angle),
        'ode_within_one_deg_from_s': settling_time(to, ode_angle),
        'angle_integral_max_residual_deg': max_abs(np.rad2deg(g['bar_theta_rad'] - g['bar_theta_rad'][0] - integral)),
        'force_measured_after_2s_max_error_N': max_abs(g['force_measured_N'][t >= 2] - measured[t >= 2]),
    }
    assert max_abs(g['hat_theta_rad'] + g['beta_rad'] - g['bar_theta_rad']) < 1e-12
    assert max_abs(g['force_x_command_N'] - active_force*np.sin(g['bar_theta_rad'])) < 1e-10
    assert max_abs(g['force_z_command_N'] + (1-blend)*config_force +
                   active_force*np.cos(g['bar_theta_rad'])) < 1e-10
    assert max_abs(g['force_command_N'] - (1-blend)*config_force - active_force) < 1e-10
    limits = {'after_8s_position_difference_m': 0.001, 'after_8s_velocity_difference_mps': 0.005,
              'after_2s_force_difference_N': 0.5, 'after_2s_angle_difference_deg': 1,
              'angle_max_magnitude_deg': 20.5, 'final_angle_deg': 0.1,
              'within_one_deg_from_s': 2, 'angle_integral_max_residual_deg': 1}
    combined['thresholds'] = limits
    combined['passed'] = all(combined[key] is not None and abs(combined[key]) < limit
                             for key, limit in limits.items())
    return combined


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--half-step', type=Path, required=True)
    parser.add_argument('--ode', type=Path, required=True)
    args = parser.parse_args()
    ode = load(args.ode)
    runs = []
    data = []
    for run in (args.run, args.half_step):
        config = json.loads((run/'iac1_run_config.json').read_text())
        assert config['controller'] == 'iac1'
        control, contact = (load(run/f'iac1_{name}.csv') for name in ('controller', 'contact'))
        # Normal adaptation drives a posture and force transient during startup.
        geometry = verify(run, 'iac1', min_force=0, posture_after_s=2)
        comparison = compare(control, contact, ode, config['tool']['radius'])
        runs.append({'directory': str(run), 'sphere_validation': geometry,
                     'comparison': comparison, 'passed': geometry['passed'] and comparison['passed']})
        data.append(control)

    g, half = data
    t, th = g['time_s'], half['time_s']
    assert abs(runs[0]['sphere_validation']['physics_step_s'] -
               2 * runs[1]['sphere_validation']['physics_step_s']) < 1e-12
    step = {
        'position_max_difference_m': max_abs(np.hypot(*(
            g[col] - np.interp(t, th, half[col]) for col in ('px_m', 'pz_m')))),
        'angle_max_difference_deg': max_abs(np.rad2deg(
            g['bar_theta_rad'] - np.interp(t, th, half['bar_theta_rad']))),
    }
    step['passed'] = bool(step['position_max_difference_m'] < 1e-4 and
                          step['angle_max_difference_deg'] < 0.1)
    inputs = [args.ode, *(p for run in (args.run, args.half_step) for p in
                          run.glob('iac1_*') if p.suffix in {'.csv', '.urdf', '.json', '.sdf', '.yaml'})]
    result = {'runs': runs, 'step_comparison': step,
              'sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(inputs)},
              'passed': all(run['passed'] for run in runs) and step['passed']}
    (args.run.parent/'iac1_comparison.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    assert result['passed'], 'IAC1 validation failed'


if __name__ == '__main__':
    main()
