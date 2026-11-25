#!/usr/bin/env python3
"""Validate the FR3 IAC1E2 sphere runs against the matched MATLAB ODE."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from fic1_compare import load
from fic1_sphere_verify import verify
from iac1_verify import compare, max_abs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--half-step', type=Path, required=True)
    parser.add_argument('--ode', type=Path, required=True, help='Path to iac1e2_ode.csv')
    args = parser.parse_args()
    ode_report = args.ode.with_name('iac1e2_ode_validation.json')
    reference = json.loads(ode_report.read_text())
    assert reference['checks']['passed']
    model = reference['config']
    ode = load(args.ode)
    runs, controller_data = [], []
    for run in (args.run, args.half_step):
        config = json.loads((run/'iac1e2_run_config.json').read_text())
        assert config['controller'] == 'iac1e2' and model['kf'] > 0
        for name in ('scenario', 'duration', 'fd', 'kf', 'kp', 'kv', 'startup_s', 'initial_normal_force'):
            assert config[name] == model[name], f'Mismatched {name}'
        for name, value in model['tool'].items():
            assert abs(value-config['tool'][name]) < 1e-12, f'Mismatched tool {name}'
        g, contact = (load(run/f'iac1e2_{name}.csv') for name in ('controller', 'contact'))
        assert np.array_equal(g['force_measured_N'], g['wrench_z'])
        preload = model['initial_normal_force']
        assert abs(g['force_command_N'][0]-preload) < 1e-12
        assert abs(ode['force_N'][0]-preload) < 1e-12
        assert abs(g['force_measured_N'][0]-preload) < 0.25
        geometry = verify(run, 'iac1e2', min_force=0, posture_after_s=2)
        comparison = compare(g, contact, ode, 0, kf=model['kf'], gamma=model['gamma'], fd=model['fd'])
        t = g['time_s']
        active = t >= model['startup_s']
        correction = max_abs(g['force_command_N'][active]-model['fd'])
        assert correction > 1e-3, 'The active force command must respond to measured reaction.'
        comparison['active_force_feedback_max_N'] = correction
        comparison['force_estimate_at_activation_N'] = float(g['force_measured_N'][0])
        for name in ('q', 'dq', 'total'):
            error = [max_abs(g[f'{name}{i}']-np.interp(t, ode['time_s'], ode[f'{name}{i}'])) for i in (2, 4)]
            comparison[f'all_{name}_difference'] = dict(zip(('2', '4'), error))
        runs.append({'directory': str(run), 'sphere_validation': geometry, 'comparison': comparison,
                     'passed': geometry['passed'] and comparison['passed']})
        controller_data.append(g)

    g, half = controller_data
    def step_difference(column):
        return g[column]-np.interp(g['time_s'], half['time_s'], half[column])

    pos = max_abs(np.hypot(step_difference('px_m'), step_difference('pz_m')))
    angle = max_abs(np.rad2deg(step_difference('bar_theta_rad')))
    assert abs(runs[0]['sphere_validation']['physics_step_s'] -
               2*runs[1]['sphere_validation']['physics_step_s']) < 1e-12
    step = {'position_max_difference_m': pos, 'angle_max_difference_deg': angle,
            'passed': pos < 1e-4 and angle < 0.1}
    paths = [args.ode, ode_report]
    for run in (args.run, args.half_step):
        paths.extend(p for p in run.glob('iac1e2_*') if p.suffix in {'.csv', '.urdf', '.json', '.sdf', '.yaml'})
    result = {'ode': reference, 'runs': runs, 'step_comparison': step,
              'sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)},
              'passed': all(run['passed'] for run in runs) and step['passed']}
    (args.run.parent/'iac1e2_comparison.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    assert result['passed'], 'IAC1E2 validation failed'


if __name__ == '__main__':
    main()
