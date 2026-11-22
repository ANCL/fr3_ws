#!/usr/bin/env python3
"""Compare seven-axis Gazebo directly with the saved hmfc FR3 -20 degree ODE."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from fic1_compare import load

DEFAULT_ODE = Path('../hmfc/results/fic1_nac1_iac1_fr3_20deg/fic1/wam_move_kf_0.csv')


def compare(run, ode_path):
    g, c, o = load(run / 'fic1_controller.csv'), load(run / 'fic1_contact.csv'), load(ode_path)
    t, stamp = g['time_s'], g['sim_time_s']
    assert t[0] == 0 and t[-1] >= 36 and np.all(np.diff(t) > 0), 'Invalid robot time'
    assert c['sim_time_s'][0] <= stamp[0] and c['sim_time_s'][-1] >= stamp[-1], 'Contact coverage'
    steady, force_mask = t >= 8, (c['sim_time_s'] >= stamp[0]+2) & (c['sim_time_s'] <= stamp[-1])
    px = 0.45 + np.interp(t, o['time_s'], o['x_t_m'])
    vx = np.interp(t, o['time_s'], o['dx_t_mps'])
    pos = np.hypot(g['px_m']-px, g['pz_m']-0.2)
    vel = np.hypot(g['vx_mps']-vx, g['vz_mps'])
    hold = {str(i): float(np.max(np.abs(g[f'q{i}']-g[f'q{i}'][0]))) for i in (1,3,5,6,7)}
    bounds = ET.parse(run / 'fic1_model.urdf')
    axes = {}
    for i in range(1,8):
        limit = bounds.find(f"joint[@name='joint{i}']/limit")
        axes[str(i)] = {
            'position_min_rad': float(g[f'q{i}'].min()), 'position_max_rad': float(g[f'q{i}'].max()),
            'speed_max_radps': float(np.max(np.abs(g[f'dq{i}']))),
            'command_max_Nm': float(np.max(np.abs(g[f'tau{i}']))),
            'total_max_Nm': float(np.max(np.abs(g[f'total{i}']))),
            'rate_max_Nmps': float(np.max(np.abs(np.diff(g[f'tau{i}'])/np.diff(t)))),
            'passed': bool(np.min(g[f'q{i}'])>float(limit.get('lower')) and
                np.max(g[f'q{i}'])<float(limit.get('upper')) and
                np.max(np.abs(g[f'dq{i}']))<float(limit.get('velocity')) and
                np.max(np.abs(g[f'tau{i}']))<float(limit.get('effort')) and
                np.max(np.abs(np.diff(g[f'tau{i}'])/np.diff(t)))<=1000+1e-6)}
    ferror = max(float(np.max(np.abs(c[name][force_mask]-10))) for name in ('force_min_N','force_max_N'))
    geom = max(float(np.max(np.abs(g[name]-np.interp(stamp,c['sim_time_s'],c[name])))) for name in ('px_m','pz_m'))
    report = {
        'ode_source': str(ode_path.resolve()), 'ode_sha256': hashlib.sha256(ode_path.read_bytes()).hexdigest(),
        'samples': int(t.size), 'duration_s': float(t[-1]), 'startup_s': 1, 'ode_steady_from_s': 8,
        'position_all_max_difference_m': float(pos.max()), 'velocity_all_max_difference_mps': float(vel.max()),
        'position_steady_max_difference_m': float(pos[steady].max()),
        'velocity_steady_max_difference_mps': float(vel[steady].max()),
        'force_after_2s_max_difference_N': ferror, 'force_after_2s_min_N': float(c['force_min_N'][force_mask].min()),
        'force_startup_max_N': float(c['force_max_N'][(c['sim_time_s']>=stamp[0]) & (c['sim_time_s']<=stamp[0]+1)].max()),
        'normal_gap_all_max_m': float(np.maximum(g['pz_m']-0.2,0).max()),
        'force_startup_min_N': float(c['force_min_N'][(c['sim_time_s']>=stamp[0]) & (c['sim_time_s']<=stamp[0]+1)].min()),
        'posture_max_error_rad': hold, 'axes': axes,
        'sigma_min': float(g['sigma'].min()), 'model_state_max_error': float(g['model_q_error'].max()),
        'model_time_error_max_s': float(g['model_time_error_s'].max()),
        'period_min_s': float(np.diff(t).min()), 'period_max_s': float(np.diff(t).max()),
        'compute_median_us': float(np.median(g['compute_us'])), 'compute_max_us': float(g['compute_us'].max()),
        'limited_samples': int(g['limited'].sum()), 'contact_model_position_max_m': geom,
        'force_estimate_final_N': float(g['wrench_z'][-1]),
        'command_state_max_error_Nm':float(g['command_state_error_Nm'].max()),
        'contact_force_all_min_N':float(c['force_min_N'][(c['sim_time_s']>=stamp[0]) & (c['sim_time_s']<=stamp[-1])].min()),
        'contact_force_all_max_N':float(c['force_max_N'][(c['sim_time_s']>=stamp[0]) & (c['sim_time_s']<=stamp[-1])].max()),
        'thresholds': {'ode_steady_from_s':8,'position_m':0.001,'velocity_mps':0.005,
                       'force_after_2s_N':0.5,'posture_rad':0.01,'sigma_min':0.02,
                       'period_max_s':0.0021,'model_state_error':1e-9,'rate_Nmps':1000,'contact_min_N':9.5,'contact_max_N':10.5,'gap_max_m':1e-9,'command_state_error_Nm':1e-9}}
    report['passed'] = bool(pos[steady].max()<0.001 and vel[steady].max()<0.005 and
        ferror<0.5 and max(hold.values())<0.01 and g['sigma'].min()>0.02 and
        g['model_q_error'].max()<1e-9 and np.diff(t).max()<=0.0021 and
        g['limited'].sum()==0 and report['contact_force_all_min_N']>9.5 and
        report['contact_force_all_max_N']<10.5 and report['normal_gap_all_max_m']<=1e-9 and
        report['command_state_max_error_Nm']<1e-9 and geom<5e-5 and all(a['passed'] for a in axes.values()))
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', type=Path, required=True)
    p.add_argument('--ode', type=Path, default=DEFAULT_ODE)
    args = p.parse_args()
    result = compare(args.run,args.ode)
    (args.run/'fic1_validation.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    assert result['passed'], 'Seven-axis acceptance failed'


if __name__ == '__main__':
    main()
