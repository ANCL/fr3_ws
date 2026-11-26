#!/usr/bin/env python3
"""Verify exp020 zero-displacement regulation and draw LaTeX-labeled curves."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load_run(path, *, allow_incomplete=False):
    settings = json.loads((path / 'regulation_config.json').read_text())
    if not allow_incomplete:
        assert (path / 'regulation_complete.txt').is_file(), path
    control = np.genfromtxt(path / 'regulation.csv', names=True, delimiter=',')
    contact = np.genfromtxt(path / 'contact.csv', names=True, delimiter=',', invalid_raise=False)
    t = control['time_s']
    sim = control['sim_time_s']
    assert len(t) > 1 and t[0] < 0.002
    if not allow_incomplete:
        assert len(t) > 10000 and t[-1] >= settings['duration_s']
    assert np.all(np.diff(sim) > 0) and np.max(np.diff(sim)) < 0.0011
    assert all(np.all(np.isfinite(control[name])) for name in control.dtype.names)
    contact = contact[(contact['sim_time_s'] >= sim[0]-0.001) & np.isfinite(contact['force_N'])]
    assert contact['sim_time_s'][-1] >= sim[-1]-0.002
    force = np.interp(sim, contact['sim_time_s'], contact['force_N'])
    active_contact = (contact['sim_time_s'] >= sim[0]) & (contact['sim_time_s'] <= sim[-1])
    return settings, control, contact[active_contact], force


def check(path):
    settings, control, contact, force = load_run(path)
    t = control['time_s']
    sim = control['sim_time_s']
    late = t >= t[-1]-2
    target = settings['desired_force_N']
    x, y, z = (control[key] for key in ('x_m', 'y_m', 'z_m'))
    xy_error = np.hypot(x-control['xd_m'], y-control['yd_m'])
    torque = np.column_stack([control[f'tau{i}'] for i in range(1,8)])
    force_loss = float(np.min(contact['force_min_N']))
    true_error = float(np.max(abs(force[late]-target)))
    estimated_error = float(np.max(abs(control['fm_N'][late]-target)))
    force_error = np.maximum(abs(force-target), abs(control['fm_N']-target))
    outside_band = t[(t >= settings['force_ramp_s']) & (force_error > 0.1)]
    settle = float(outside_band[-1] + np.median(np.diff(t)) if len(outside_band) else settings['force_ramp_s'])
    report = dict(
        physics_step_s=settings['physics_step_s'], samples=len(t), duration_s=float(t[-1]),
        minimum_contact_force_N=force_loss, peak_contact_force_N=float(np.max(contact['force_max_N'])),
        final_true_force_N=float(force[-1]), final_estimated_force_N=float(control['fm_N'][-1]),
        last_2s_max_true_error_N=true_error, last_2s_max_estimated_error_N=estimated_error,
        settling_time_s=settle, peak_tangential_drift_m=float(np.max(xy_error)),
        normal_travel_m=float(np.ptp(z)), peak_tilt_deg=float(np.rad2deg(np.max(abs(control['tilt_rad'])))),
        initial_effective_angle_deg=float(np.rad2deg(control['bar_rad'][0])),
        peak_effective_angle_deg=float(np.rad2deg(np.max(abs(control['bar_rad'])))),
        min_stem_clearance_m=float(np.min(contact['stem_clearance_min_m'])),
        peak_torque_Nm=np.max(abs(torque),axis=0).tolist(),
        peak_torque_rate_Nm_s=float(np.max(abs(np.diff(torque,axis=0)/np.diff(sim)[:,None]))),
        limited_samples=int(np.sum(control['limited'])))
    report['passed'] = bool(
        true_error <= 0.1 and estimated_error <= 0.1 and force_loss > 0
        and report['peak_tangential_drift_m'] < 0.0001 and report['peak_tilt_deg'] < 0.1
        and abs(report['initial_effective_angle_deg']) < 1e-10
        and report['peak_effective_angle_deg'] < 0.1 and report['min_stem_clearance_m'] > 0
        and np.all(np.max(abs(torque),axis=0) <= np.array([12]*4+[5]*3))
        and report['peak_torque_rate_Nm_s'] <= 100+1e-6)
    (path/'regulation_validation.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return control, force, report


def plot(run, force, output):
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    t = run['time_s']

    def chart(filename, panels):
        fig, axes = plt.subplots(len(panels),1,sharex=True,
                                 figsize=(3.5, 1.18*len(panels)),layout='constrained')
        for ax, (ylabel, curves) in zip(np.atleast_1d(axes), panels):
            for key, values in curves:
                ax.plot(t,values,label=key,lw=0.8)
            ax.set_ylabel(ylabel)
            ax.legend(loc='best',ncol=min(4,len(curves)),frameon=False,fontsize=7)
        np.atleast_1d(axes)[-1].set_xlabel(r'$t\;[\mathrm{s}]$')
        fig.savefig(output/(filename+'.pdf'))
        fig.savefig(output/(filename+'.png'),dpi=210)
        plt.close(fig)

    chart('force_and_adaptation', [
        (r'$f\;[\mathrm{N}]$', [(r'$f_d$',run['fd_N']),(r'$f_m$',run['fm_N']),(r'$f$',force)]),
        (r'$u_f\;[\mathrm{N}]$', [(r'$u_f$',run['uf_N'])]),
        (r'$\theta\;[\mu\mathrm{rad}]$', [(r'$\hat\theta$',run['hat_rad']*1e6),
           (r'$\beta$',run['beta_rad']*1e6),(r'$\bar\theta$',run['bar_rad']*1e6)]),
    ])
    chart('position_velocity_attitude', [
        (r'$\Delta p\;[\mu\mathrm{m}]$', [(f'$\\Delta {q}$',(run[q+'_m']-run[q+'_m'][0])*1e6)
                                        for q in 'xyz']),
        (r'$v\;[\mathrm{mm/s}]$', [(f'$v_{q}$',run[f'v{q}_mps']*1e3) for q in 'xyz']),
        (r'$\psi\;[\mathrm{deg}]$', [(r'$\psi$',np.rad2deg(run['tilt_rad']))]),
    ])
    chart('joint_responses', [
        (r'$\Delta q\;[\mu\mathrm{rad}]$', [(f'$q_{i}$',(run[f'q{i}']-run[f'q{i}'][0])*1e6)
                                          for i in range(1,8)]),
        (r'$\dot q\;[\mathrm{rad/s}]$', [(f'$\\dot q_{i}$',run[f'dq{i}']) for i in range(1,8)]),
        (r'$\tau\;[\mathrm{N\,m}]$', [(f'$\\tau_{i}$',run[f'tau{i}']) for i in range(1,8)]),
    ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--half', type=Path)
    args = parser.parse_args()
    control, force, result = check(args.run)
    plot(control, force, args.run)
    if args.half:
        half, half_force, half_result = check(args.half)
        t = control['time_s']
        late = (t>=2) & (t<=half['time_s'][-1])
        delta = float(np.max(np.abs(force[late]-np.interp(t[late],half['time_s'],half_force))))
        compare = {'after_2s_max_contact_force_difference_N': delta,
                   'passed': result['passed'] and half_result['passed'] and delta<=0.1}
        (args.run/'regulation_step_comparison.json').write_text(json.dumps(compare,indent=2)+'\n')
        print(json.dumps(compare,indent=2))
        if not compare['passed']:
            raise SystemExit(1)
    elif not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
