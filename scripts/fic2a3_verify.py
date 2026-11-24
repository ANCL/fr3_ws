#!/usr/bin/env python3
"""Verify FIC2A3 sphere contact, intrinsic references and paired physics steps."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from fic1_compare import load
from fic1_sphere_verify import kinematics, verify


def verify_run(run):
    report = verify(run, 'fic2a3', held_joints=(1, 3, 5, 7))
    config = json.loads((run / 'fic2a3_run_config.json').read_text())
    assert config['controller'] == 'fic2a3'
    data = load(run / 'fic2a3_controller.csv')
    assert all(np.isfinite(data[name]).all() for name in data.dtype.names)
    t = data['time_s']
    s = np.clip(t / 36, 0, 1)
    x_ref = 0.45 + 0.10 + 0.20 * s**3 * (10 - 15*s + 6*s**2)
    vx_ref = (0.20 * 30 / 36) * s**2 * (1-s)**2
    _, frames, _ = kinematics(run, data, 'fic2a3')
    tool_axis = frames['fr3_link8'][:, :3, 2]
    pitch = np.arctan2(tool_axis[:, 2], tool_axis[:, 0])
    pitch_error = np.abs(data['psi_rad'] - data['psi_d_rad'])
    pitch_rate_error = np.abs(data['dpsi_radps'] - data['dpsi_d_radps'])
    startup = np.clip(t, 0, 1)
    blend = startup**3 * (10 - 15*startup + 6*startup**2)
    pitch_command = blend * (-25 * (data['psi_rad'] - data['psi_d_rad']) - 22 * data['dpsi_radps'])
    references_match = (np.allclose(data['pdx_m'], x_ref, rtol=0, atol=1e-12) and
        np.allclose(data['pdz_m'], config['plane_z'] + config['tool']['radius'], rtol=0, atol=1e-12) and
        np.allclose(data['vdx_mps'], vx_ref, rtol=0, atol=1e-12) and np.all(data['vdz_mps'] == 0) and
        np.all(data['psi_d_rad'] == -np.pi/2) and np.all(data['dpsi_d_radps'] == 0))
    report.update({
        'pitch_initial_rad': float(data['psi_rad'][0]),
        'pitch_final_error_rad': float(pitch_error[-1]),
        'pitch_after_8s_max_error_rad': float(pitch_error[t >= 8].max()),
        'pitch_rate_after_8s_max_error_radps': float(pitch_rate_error[t >= 8].max()),
        'pitch_fk_max_error_rad': float(np.abs(pitch - data['psi_rad']).max()),
        'pitch_command_max_error_radps2': float(np.abs(data['upsi_radps2'] - pitch_command).max()),
        'intrinsic_references_match': bool(references_match),
    })
    report['thresholds'].update({'pitch_after_8s_rad': 1e-3, 'pitch_rate_after_8s_radps': 1e-3,
                                'pitch_final_rad': 1e-4})
    report['passed'] = bool(report['passed'] and references_match and report['pitch_fk_max_error_rad'] < 1e-10 and
        report['pitch_command_max_error_radps2'] < 1e-10 and report['pitch_after_8s_max_error_rad'] < 1e-3 and
        report['pitch_rate_after_8s_max_error_radps'] < 1e-3 and report['pitch_final_error_rad'] < 1e-4)
    (run / 'fic2a3_validation.json').write_text(json.dumps(report, indent=2) + '\n')
    return report, data, config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--half-step', type=Path, required=True)
    args = parser.parse_args()
    main_report, a, main_config = verify_run(args.run)
    half_report, b, half_config = verify_run(args.half_step)
    main_step, half_step = main_config.pop('physics_step'), half_config.pop('physics_step')
    same_case = main_config == half_config and main_step == 2*half_step
    names = ('px_m', 'pz_m', 'psi_rad')
    dx, dz, da = [a[name] - np.interp(a['time_s'], b['time_s'], b[name]) for name in names]
    position = float(np.hypot(dx, dz).max())
    pitch = float(np.abs(da).max())
    step = {'main_physics_step_s': main_step, 'half_physics_step_s': half_step,
            'same_case': same_case, 'position_max_difference_m': position, 'pitch_max_difference_rad': pitch,
            'position_difference_limit_m': 1e-4, 'pitch_difference_limit_rad': 1e-3,
            'passed': same_case and position < 1e-4 and pitch < 1e-3}
    output = args.run.parent
    (output / 'fic2a3_step_comparison.json').write_text(json.dumps(step, indent=2) + '\n')
    print(json.dumps({'main': main_report, 'half_step': half_report, 'comparison': step}, indent=2))
    assert main_report['passed'] and half_report['passed'] and step['passed'], 'FIC2A3 acceptance failed'
    paths = [p for directory in (args.run, args.half_step) for p in directory.iterdir()
             if p.suffix in ('.csv', '.json', '.urdf', '.sdf', '.yaml')]
    paths += [p for p in Path('src/fr3_hmfc').rglob('*') if p.suffix in ('.cpp', '.hpp', '.py', '.xacro', '.json')]
    paths += [Path('scripts')/name for name in ('fic1_run.py', 'fic1_compare.py', 'sphere_tool_check.py',
              'fic1_sphere_verify.py', 'fic1_sphere_plot.py', 'fic2a3_verify.py')]
    paths += list(Path('install/fr3_hmfc/lib').glob('libfic1_seven_*.so'))
    provenance = {'sha256': {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(paths)}}
    (output / 'fic2a3_provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')


if __name__ == '__main__':
    main()
