#!/usr/bin/env python3
"""Check the matched exp020 friction runs and plot their disturbance responses."""
import argparse
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from iac1e2_exp020_regulation_report import load_run, plot


def check(path):
    complete = (path/'regulation_complete.txt').is_file()
    config, control, contact, reaction = load_run(path, allow_incomplete=not complete)
    stop = None
    if not complete:
        errors = re.findall(r'\[ERROR\].*?\[iac1e2_regulation\]: (.+)',
                            (path/'regulation_launch.log').read_text())
        assert errors, f'{path}: missing controller stop reason'
        stop = errors[0]
    tc, t = contact['sim_time_s'], control['sim_time_s']
    mu, amplitude = config['friction_mu'], config['tangent_disturbance_N']
    assert amplitude > 0 and t[0] < 3 < t[-1]

    def pulse(time):
        s = np.clip(np.minimum(time, 2-time)/0.25, 0, 1)
        return np.square(s)*(3-2*s)

    reference = amplitude*(pulse(tc-3)-pulse(tc-7))
    np.testing.assert_allclose(contact['disturbance_x_N'], reference, atol=1e-12, rtol=0)
    friction = np.hypot(contact['friction_x_N'], contact['friction_y_N'])
    slip_time = float(np.sum(contact['slip_time_s']))
    ratio = float(np.max(contact['friction_ratio_max']))
    if mu == 0:
        assert np.all(friction == 0) and ratio == 0 and slip_time == 0
    else:
        fx = contact['friction_x_N']
        assert np.min(fx) < -0.05 and ratio <= 1+1e-10
        if complete:
            assert np.max(fx) > 0.05
        assert np.all(friction <= mu*contact['force_N']+1e-10)
    np.testing.assert_allclose(control['bar_rad'][0], 0, atol=1e-12, rtol=0)
    np.testing.assert_array_equal(control['xd_m'], np.full(t.shape, control['xd_m'][0]))
    np.testing.assert_array_equal(control['yd_m'], np.full(t.shape, control['yd_m'][0]))

    target = config['desired_force_N']
    estimated = control['fm_N']
    force_error = np.maximum(np.abs(reaction-target), np.abs(estimated-target))
    during = (t>=3) & (t<=9)
    recovered = t>=11
    offset = np.hypot(control['x_m']-control['xd_m'], control['y_m']-control['yd_m'])
    torques = np.column_stack([control[f'tau{i}'] for i in range(1,8)])
    assert np.all(np.isfinite(contact['disturbance_x_N'])) and np.all(np.isfinite(friction))
    report = {
        'mu': mu,
        'disturbance_N': amplitude,
        'physics_step_s': config['physics_step_s'],
        'samples': len(t), 'complete': complete, 'last_sim_time_s': float(t[-1]),
        'stop_reason': stop, 'last_tool_tilt_deg': float(np.rad2deg(control['tilt_rad'][-1])),
        'last_effective_angle_deg': float(np.rad2deg(control['bar_rad'][-1])),
        'min_contact_N': float(np.min(contact['force_min_N'])),
        'peak_friction_N': float(np.max(friction)),
        'peak_friction_utilization': ratio,
        'slip_time_s': slip_time,
        'pulse_max_force_error_N': float(np.max(force_error[during])),
        'pulse_max_true_force_error_N': float(np.max(np.abs(reaction[during]-target))),
        'pulse_max_estimated_force_error_N': float(np.max(np.abs(estimated[during]-target))),
        'recovery_max_force_error_N': float(np.max(force_error[recovered])) if complete else None,
        'peak_tangential_drift_mm': float(1000*np.max(offset)),
        'peak_tool_tilt_deg': float(np.rad2deg(np.max(abs(control['tilt_rad'])))),
        'peak_effective_angle_deg': float(np.rad2deg(np.max(abs(control['bar_rad'])))),
        'min_stem_clearance_mm': float(1000*np.min(contact['stem_clearance_min_m'])),
        'torque_limited_samples': int(np.sum(control['limited'])),
        'peak_torque_rate_Nm_s': float(np.max(abs(np.diff(torques,axis=0)/np.diff(t)[:,None]))),
    }
    report['passed'] = bool(
        complete and report['min_contact_N']>0 and report['pulse_max_force_error_N']<=0.4
        and report['recovery_max_force_error_N']<=0.1 and report['peak_tangential_drift_mm']<=5
        and report['peak_tool_tilt_deg']<=0.25 and report['peak_effective_angle_deg']<=25
        and report['min_stem_clearance_mm']>0 and report['torque_limited_samples']==0
        and report['peak_torque_rate_Nm_s']<=100+1e-6
        and np.all(np.max(abs(torques),axis=0)<=np.array([12]*4+[5]*3)))
    (path/'friction_validation.json').write_text(json.dumps(report,indent=2)+'\n')
    plot(control,reaction,path)
    return config, control, contact, reaction, report


def comparison_plot(runs, output):
    plt.rcParams.update({'font.family':'serif','font.size':8,'pdf.fonttype':42,
                         'mathtext.fontset':'stix','axes.grid':True,'grid.alpha':0.25})
    fig, axes = plt.subplots(4,1,sharex=True,figsize=(3.5,4.85),layout='constrained')
    reference = max((contact for _, _, contact, _, _ in runs), key=len)
    after_startup = reference['sim_time_s'] >= 2
    axes[0].plot(reference['sim_time_s'][after_startup],reference['disturbance_x_N'][after_startup],
                 'k--',lw=.9,label=r'$d_x$')
    for config, ctrl, contact, reaction, report in runs:
        tag = rf'$\mu={report["mu"]:g}$'
        tc = contact['sim_time_s']
        t = ctrl['sim_time_s']
        selected = t>=2
        force_error = reaction-config['desired_force_N']
        axes[0].plot(tc[tc>=2],contact['friction_x_N'][tc>=2],lw=.85,label=tag)
        trace = axes[1].plot(t[selected],force_error[selected],lw=.85,label=tag)[0]
        if not report['complete']:
            axes[1].plot(t[-1],force_error[-1],marker='x',color=trace.get_color(),markersize=4)
        axes[2].plot(t[selected],1e3*(ctrl['x_m']-ctrl['xd_m'])[selected],lw=.85,label=tag)
        axes[3].plot(t[selected],np.rad2deg(ctrl['bar_rad'][selected]),lw=.85,label=tag)
    for ax, ylabel in zip(axes,[r'$d_x,F_{t,x}\;[\mathrm{N}]$',r'$f-f_d\;[\mathrm{N}]$',
                               r'$x-x_d\;[\mathrm{mm}]$',r'$\bar\theta\;[\mathrm{deg}]$']):
        ax.set_ylabel(ylabel)
        ax.set_xlim(2,12)
    axes[0].legend(ncol=4,frameon=False,fontsize=7,loc='upper right')
    axes[-1].set_xlabel(r'$t_{\mathrm{sim}}\;[\mathrm{s}]$')
    for suffix in ('pdf','png'):
        fig.savefig(output/f'friction_comparison.{suffix}',dpi=210)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path,help='contains mu00, mu02, mu05 and optional mu05_half')
    args = parser.parse_args()
    names = ['mu00','mu02','mu05']
    refined = (args.root/'mu05_half').is_dir()
    if refined:
        names.append('mu05_half')
    runs = [check(args.root/name) for name in names]
    reports = [entry[-1] for entry in runs]
    np.testing.assert_array_equal([r['mu'] for r in reports],[0,0.2,0.5]+([0.5] if refined else []))
    np.testing.assert_array_equal([r['physics_step_s'] for r in reports],[5e-5]*3+([2.5e-5] if refined else []))
    assert len({r['disturbance_N'] for r in reports}) == 1
    comparison = {'cases': reports, 'all_cases_meet_criteria': all(r['passed'] for r in reports)}
    if refined:
        assert all(entry[-1]['complete'] for entry in runs[2:]), 'Incomplete refinement pair'
        main_time, half_time = (entry[1]['sim_time_s'] for entry in runs[2:])
        main_force, half_force = (entry[3] for entry in runs[2:])
        common = (main_time>=2.5) & (main_time<=min(11.5,half_time[-1]))
        difference = float(np.max(np.abs(main_force[common]-np.interp(main_time[common],half_time,half_force))))
        comparison['refined_max_true_force_difference_N'] = difference
        comparison['refinement_passed'] = difference<=0.1
    (args.root/'friction_comparison.json').write_text(json.dumps(comparison,indent=2)+'\n')
    comparison_plot(runs[:3],args.root)
    print(json.dumps(comparison,indent=2))
    if refined and not comparison['refinement_passed']:
        raise SystemExit(1)



if __name__ == '__main__':
    main()
