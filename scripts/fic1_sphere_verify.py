#!/usr/bin/env python3
"""Verify sphere–plane contact, seven-joint limits and sampled mesh clearances."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory
from fic1_compare import load
from sphere_tool_check import transform


def kinematics(run, data, prefix='fic1'):
    root = ET.parse(run / f'{prefix}_robot.urdf').getroot()
    h = np.broadcast_to(np.eye(4), (len(data['time_s']), 4, 4)).copy()
    frames = {'fr3_link0': h.copy()}
    for i in range(1, 9):
        origin = root.find(f"joint[@name='fr3_joint{i}']/origin")
        h = h @ transform(origin.get('xyz', '0 0 0'), origin.get('rpy', '0 0 0'))
        if i <= 7:
            q = data[f'q{i}']; c, s = np.cos(q), np.sin(q)
            rotation = np.broadcast_to(np.eye(4), h.shape).copy()
            rotation[:, 0, 0] = rotation[:, 1, 1] = c
            rotation[:, 0, 1] = -s; rotation[:, 1, 0] = s
            h = h @ rotation
        frames[f'fr3_link{i}'] = h.copy()
    config = json.loads((run / f'{prefix}_run_config.json').read_text())
    center = h[:, :3, 3] + config['tool']['tcp_z']*h[:, :3, 2]
    return root, frames, center


def mesh_vertices(path):
    mesh = path.read_bytes(); count = int.from_bytes(mesh[80:84], 'little')
    assert len(mesh) == 84+50*count
    return np.unique(np.ndarray((count, 3, 3), dtype='<f4', buffer=mesh, offset=96,
                               strides=(50, 12, 4)).reshape(-1, 3), axis=0)


def verify(run, prefix='fic1', *, min_force=9.5, max_force=10.5, posture_after_s=0,
           held_joints=(1, 3, 5, 6, 7)):
    g, c = load(run / f'{prefix}_controller.csv'), load(run / f'{prefix}_contact.csv')
    config = json.loads((run / f'{prefix}_run_config.json').read_text())
    assert config['spherical_tool'] and config['contact']
    t, stamp = g['time_s'], g['sim_time_s']
    assert t[0] == 0 and t[-1] >= 36 and len(t) == 36001 and np.all(np.diff(t) > 0)
    assert c['sim_time_s'][0] <= stamp[0] and c['sim_time_s'][-1] >= stamp[-1]
    contact_mask = (c['sim_time_s'] >= stamp[0]) & (c['sim_time_s'] <= stamp[-1])
    root, frames, center = kinematics(run, g, prefix)
    fk_error = max(float(np.max(np.abs(center[:, index]-g[col]))) for index, col in [(0, 'px_m'), (2, 'pz_m')])
    description = Path(get_package_share_directory('franka_description'))
    clearances = {}; max_mesh_radius = 0
    for i in range(4, 8):
        v = mesh_vertices(description / f'meshes/robots/fr3/collision/link{i}.stl')
        max_mesh_radius = max(max_mesh_radius, float(np.linalg.norm(v, axis=1).max()))
        h = frames[f'fr3_link{i}']; minimum = float('inf')
        for start in range(0, len(t), 512):
            heights = h[start:start+512, 2, :3] @ v.T + h[start:start+512, 2, 3, None]
            minimum = min(minimum, float(heights.min()-config['plane_z']))
        clearances[f'fr3_link{i}'] = minimum
    # Arc speed <= reach bound * sum(abs(dq)); speed maxima include every physics step.
    reach = max_mesh_radius + sum(np.linalg.norm(np.fromstring(
        root.find(f"joint[@name='fr3_joint{i}']/origin").get('xyz', '0 0 0'), sep=' ')) for i in range(1, 9))
    interval_margin = float(reach*c['joint_speed_l1_max_radps'][contact_mask].max()*np.diff(stamp).max())
    axes = {}
    for i in range(1, 8):
        limit = root.find(f"joint[@name='fr3_joint{i}']/limit")
        q, dq, tau = g[f'q{i}'], g[f'dq{i}'], g[f'tau{i}']
        rate = float(np.abs(np.diff(tau)/np.diff(t)).max())
        axes[str(i)] = {'position_min_rad': float(q.min()), 'position_max_rad': float(q.max()),
            'speed_max_radps': float(np.abs(dq).max()), 'command_max_Nm': float(np.abs(tau).max()),
            'total_max_Nm': float(np.abs(g[f'total{i}']).max()), 'rate_max_Nmps': rate,
            'passed': bool(q.min()>float(limit.get('lower')) and q.max()<float(limit.get('upper')) and
                np.abs(dq).max()<float(limit.get('velocity')) and np.abs(tau).max()<float(limit.get('effort')) and
                np.abs(g[f'total{i}']).max()<float(limit.get('effort')) and rate<=1000+1e-6)}
    fmin = float(c['force_min_N'][contact_mask].min()); fmax = float(c['force_max_N'][contact_mask].max())
    position_error = np.hypot(g['px_m']-g['pdx_m'], g['pz_m']-g['pdz_m'])
    velocity_error = np.hypot(g['vx_mps']-g['vdx_mps'], g['vz_mps']-g['vdz_mps'])
    plane = config['plane_z']; radius = config['tool']['radius']
    depth = plane+radius-g['pz_m']
    stem_min = float(c['stem_clearance_min_m'][contact_mask].min())
    posture_error = np.max([np.abs(g[f'q{i}']-g[f'q{i}'][0]) for i in held_joints], axis=0)
    settled_posture = float(posture_error[t >= posture_after_s].max())
    contact_position_error = max(float(np.abs(g[name]-np.interp(stamp, c['sim_time_s'], c[name])).max()) for name in ('px_m', 'pz_m'))
    force = np.interp(stamp, c['sim_time_s'], c['force_N'])
    report = {'samples': len(t), 'duration_s': float(t[-1]), 'physics_step_s': config['physics_step'],
        'force_all_min_N': fmin, 'force_all_max_N': fmax, 'force_final_N': float(force[-1]),
        'force_estimate_after_2s_max_error_N': float(np.abs(g['wrench_z'][t>=2]-force[t>=2]).max()),
        'position_all_max_error_m': float(position_error.max()), 'position_after_8s_max_error_m': float(position_error[t>=8].max()),
        'velocity_after_8s_max_error_mps': float(velocity_error[t>=8].max()), 'position_final_error_m': float(position_error[-1]),
        'tangential_final_error_m': float(abs(g['px_m'][-1]-g['pdx_m'][-1])),
        'sphere_compression_max_m': float(depth.max()), 'sphere_separation_max_m': float(np.maximum(-depth, 0).max()),
        'flange_clearance_sampled_min_m': float((frames['fr3_link8'][:, 2, 3]-plane).min()),
        'stem_clearance_physics_min_m': stem_min, 'distal_mesh_clearance_sampled_m': clearances,
        'mesh_sampling_interval_max_s': float(np.diff(stamp).max()), 'interval_motion_bound_m': interval_margin,
        'distal_mesh_clearance_continuous_lower_m': min(clearances.values())-interval_margin,
        'posture_max_error_rad': float(posture_error.max()), 'sigma_min': float(g['sigma'].min()),
        'posture_after_startup_max_error_rad': settled_posture, 'limited_samples': int(g['limited'].sum()),
        'model_state_max_error': float(g['model_q_error'].max()), 'model_time_error_max_s': float(g['model_time_error_s'].max()),
        'command_state_max_error_Nm': float(g['command_state_error_Nm'].max()), 'period_max_s': float(np.diff(t).max()),
        'compute_median_us': float(np.median(g['compute_us'])), 'compute_max_us': float(g['compute_us'].max()),
        'forward_kinematics_max_error_m': fk_error, 'contact_model_position_max_error_m': contact_position_error, 'axes': axes,
        'thresholds': {'force_min_N': min_force, 'force_max_N': max_force, 'final_position_m': 1e-4, 'final_force_N': 0.1,
            'compression_m': 1e-4, 'clearance_m': 0, 'posture_rad': 0.01, 'posture_after_s': posture_after_s,
            'sigma_min': 0.02, 'period_max_s': 0.0021}}
    report['passed'] = bool(fmin>min_force and (max_force is None or fmax<max_force) and
        position_error[-1]<1e-4 and abs(force[-1]-10)<0.1 and
        0<depth.min() and depth.max()<1e-4 and stem_min>0 and report['distal_mesh_clearance_continuous_lower_m']>0 and
        settled_posture<0.01 and g['sigma'].min()>0.02 and g['limited'].sum()==0 and g['model_q_error'].max()<1e-9 and
        report['command_state_max_error_Nm']<1e-9 and np.diff(t).max()<=0.0021 and fk_error<1e-10 and
        contact_position_error<5e-5 and all(axis['passed'] for axis in axes.values()) and
        center[:, 0].min()>0.25 and center[:, 0].max()<0.95 and np.abs(center[:, 1]).max()<0.225)
    (run / f'{prefix}_validation.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--half-step', type=Path)
    args = parser.parse_args()
    report = verify(args.run)
    print(json.dumps(report, indent=2))
    assert report['passed'], 'Sphere experiment acceptance failed'
    runs = [args.run]
    if args.half_step:
        half = verify(args.half_step); assert half['passed'], 'Half-step acceptance failed'
        a, b = load(args.run/'fic1_controller.csv'), load(args.half_step/'fic1_controller.csv')
        error = np.hypot(*[a[col]-np.interp(a['time_s'], b['time_s'], b[col]) for col in ('px_m', 'pz_m')])
        step = {'passed': bool(error.max()<1e-4), 'position_max_difference_m': float(error.max()),
                'main_physics_step_s': report['physics_step_s'], 'half_physics_step_s': half['physics_step_s']}
        (args.run.parent/'step_comparison.json').write_text(json.dumps(step, indent=2)+'\n')
        assert step['passed'], 'Physics step comparison failed'
        runs.append(args.half_step)
    paths = [p for directory in runs for p in directory.iterdir() if p.suffix in ('.csv', '.json', '.urdf', '.sdf', '.yaml')]
    paths += [p for p in Path('src/fr3_hmfc').rglob('*') if p.suffix in ('.cpp', '.hpp', '.py', '.xacro')]
    paths += list(Path('scripts').glob('*sphere*.py'))
    paths += [Path('install/fr3_hmfc/lib')/name for name in
              ('libfic1_seven_controller.so', 'libfic1_seven_hardware.so', 'libfic1_seven_contact.so')]
    provenance = {'sha256': {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)},
                  'comparison': 'paired Gazebo physics steps', 'external_reference': None}
    (args.run.parent/'sphere_provenance.json').write_text(json.dumps(provenance, indent=2)+'\n')


if __name__ == '__main__':
    main()
