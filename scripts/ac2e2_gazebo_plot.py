#!/usr/bin/env python3
"""Render journal-sized plots for the intrinsic-reference Gazebo experiments."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from ac2e2_gazebo_matrix import METHODS, cases
from ac2e2_gazebo_report import load


COLORS = {'ac2e2': '#B14325', 'iac2e2': '#176589', 'fic2': '#323232', 'ac2e2_force': '#72528C',
          'ac2e2_weighted': '#60753A'}
LABELS = {'ac2e2': r'$\mathrm{AC2E2}$', 'iac2e2': r'$\mathrm{IAC2E2}$',
          'fic2': r'$\mathrm{FIC2}$', 'ac2e2_force': r'$\mathrm{AC}_{f}$',
          'ac2e2_weighted': r'$\mathrm{AC}_{G}$'}


def save(fig, axes, path, preview):
    path.parent.mkdir(parents=True, exist_ok=True)
    for ax in np.atleast_1d(axes).flat:
        ax.grid(alpha=0.24, linewidth=0.35)
        ax.tick_params(width=0.6, length=2.5, pad=2)
    fig.tight_layout(pad=0.65)
    fig.savefig(path.with_suffix('.pdf'))
    if preview:
        fig.savefig(path.with_suffix('.png'), dpi=300)
    plt.close(fig)


def signals(dataset, path, preview=True):
    run, g, c = dataset
    t = g['time_s']
    f = np.interp(g['sim_time_s'], c['sim_time_s'], c['force_N'])
    fig, axes = plt.subplots(4, 2, figsize=(7.16, 6.9), sharex=True)
    x, v, reaction, acceleration, angle, torque, q, dq = (*axes[:, 0], *axes[:, 1])
    x.plot(t, 1000*g['xd_m'], '--', color='0.45', label=r'$x_d$')
    x.plot(t, 1000*(g['px_m']-g['anchor_x_m']), label=r'$x_t$')
    v.plot(t, 1000*g['dxd_mps'], '--', color='0.45', label=r'$\dot x_d$')
    v.plot(t, 1000*g['vx_mps'], label=r'$\dot x_t$')
    reaction.axhline(run['fd'], color='0.35', linestyle=':', label=r'$f_d$')
    reaction.plot(t, f, label=r'$f$')
    reaction.plot(t, g['force_measured_N'], '--', label=r'$f_m$')
    reaction.plot(t, g['force_unblended_N'], '-.', label=r'$u_f$')
    acceleration.plot(t, g['upx'], label=r'$u_{p,x}$')
    acceleration.plot(t, g['upz'], '--', label=r'$u_{p,z}$')
    for key, style, label in (('theta_effective_rad', '-', r'$\theta_g$'),
                              ('theta_internal_rad', '--', r'$\hat\theta$'),
                              ('theta_beta_rad', ':', r'$\beta$')):
        angle.plot(t, np.rad2deg(g[key]), style, label=label)
    for i in range(1, 8):
        for ax, key in ((torque, 'total'), (q, 'q'), (dq, 'dq')):
            ax.plot(t, g[f'{key}{i}'], label=fr'${i}$', linewidth=0.7)
    for ax in (x, v, reaction, acceleration, angle):
        ax.legend(frameon=False, ncol=2)
    torque.legend(frameon=False, ncol=4, title=r'$i$')
    for ax, label in zip((x, v, reaction, acceleration, angle, torque, q, dq), (
            r'$x_t\;[\mathrm{mm}]$', r'$\dot x_t\;[\mathrm{mm/s}]$', r'$f\;[\mathrm{N}]$',
            r'$u_p\;[\mathrm{m/s^2}]$', r'$\theta\;[{}^\circ]$',
            r'$\tau_i\;[\mathrm{N\,m}]$', r'$q_i\;[\mathrm{rad}]$', r'$\dot q_i\;[\mathrm{rad/s}]$')):
        ax.set_ylabel(label)
        ax.axvline(run['startup_s'], color='0.65', linestyle=':', linewidth=0.55)
        ax.axvline(run['intrinsic_activation_s'], color='0.65', linestyle='--', linewidth=0.55)
    for ax in axes[-1, :]:
        ax.set_xlabel(r'$t\;[\mathrm{s}]$')
        ax.set_xlim(0, run['duration'])
    save(fig, axes, path, preview)


def compare_angles(root, directory):
    fig, axes = plt.subplots(4, 1, figsize=(3.5, 6.0), sharex=True)
    for ax, case, title in zip(axes, ('g_positive', 'g_zero', 'g_negative', 'lf_zero'),
                               (r'$G>0$', r'$G\approx0$', r'$G<0$', r'$L_f\approx0$')):
        ax.axhspan(-0.05, 0.05, color='0.90', zorder=0)
        ax.set_title(title, loc='right', pad=1)
        ax.set_ylabel(r'$z\;[{}^\circ]$')
        methods = [(mode, f'{mode}/angle/{case}', mode) for mode in METHODS]
        if case in ('g_zero', 'lf_zero'):
            methods.append(('ac2e2_force', f'ac2e2_force/{case}', 'ac2e2'))
        if case == 'g_negative':
            methods.append(('ac2e2_weighted', f'ac2e2_weighted/{case}', 'ac2e2'))
        for method, name, mode in methods:
            for sign, style in (('-', '--'), ('+', '-')):
                path = root / f'{name}/{sign}0.25'
                if not (path / f'{mode}_complete.txt').exists():
                    continue
                run, g, _ = load(path, mode)
                active = g['angle_enabled'] > 0
                ax.plot(g['time_s'][active]-run['intrinsic_activation_s'],
                        np.rad2deg(g['theta_effective_rad'][active]), style,
                        color=COLORS[method], label=LABELS[method] if sign == '+' else None)
        ax.legend(frameon=False, loc='best', ncol=3)
    axes[-1].set_xlabel(r'$t-t_a\;[\mathrm{s}]$')
    axes[-1].set_xlim(0, 3)
    save(fig, axes, directory / 'angle_sensitivity', True)


def compare_locking(root, directory):
    fig, axes = plt.subplots(2, 2, figsize=(7.16, 3.85), sharex=True, sharey='row')
    for col, case in enumerate(('nominal', 'lf_zero')):
        for kick, style in (('-0.008', '--'), ('+0.008', '-')):
            base = root / f'fic2/locking/{case}/{kick}/5e-05'
            if not (base / 'fic2_complete.txt').exists():
                continue
            _, g_base, contact = load(base, 'fic2')
            f_base = np.interp(g_base['sim_time_s'], contact['sim_time_s'], contact['force_N'])
            for mode in METHODS:
                path = root / f'{mode}/locking/{case}/{kick}/5e-05'
                if not (path / f'{mode}_complete.txt').exists():
                    continue
                run, g, c = load(path, mode)
                t = g['time_s']
                force = np.interp(g['sim_time_s'], c['sim_time_s'], c['force_N'])
                fc = force-np.interp(t, g_base['time_s'], f_base)
                label = LABELS[mode] if kick.startswith('+') else None
                axes[0, col].plot(t-run['intrinsic_activation_s'], np.rad2deg(g['theta_effective_rad']),
                                  style, color=COLORS[mode], label=label)
                axes[1, col].plot(t-run['intrinsic_activation_s'], fc, style, color=COLORS[mode])
        axes[0, col].set_title(r'$L_f\ne0$' if case == 'nominal' else r'$L_f\approx0$')
        axes[0, col].legend(frameon=False, loc='best')
        axes[1, col].set_xlabel(r'$t-t_a\;[\mathrm{s}]$')
        axes[1, col].set_xlim(-0.05, 1.0)
    axes[0, 0].set_ylabel(r'$z\;[{}^\circ]$')
    axes[1, 0].set_ylabel(r'$f-f_{\mathrm{FIC2}}\;[\mathrm{N}]$')
    save(fig, axes, directory / 'calibrated_angle_locking', True)


def compare_tracking(root, directory, stage, output):
    runs = [(root / name, mode) for name, mode, options in cases(stage)
            if options['physics_step'] == 0.00005]
    if not all((path / f'{mode}_complete.txt').is_file() for path, mode in runs):
        return
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 4), sharex=True)
    for path, mode in runs:
        run, g, c = load(path, mode)
        active = g['angle_enabled'] > 0
        time = g['time_s'][active] - run['intrinsic_activation_s']
        angle = np.rad2deg(g['theta_effective_rad'][active])
        position = g['xd_m'][active] - (g['px_m'][active] - g['anchor_x_m'][active])
        force = np.interp(g['sim_time_s'][active], c['sim_time_s'], c['force_N'])
        style = '-' if mode == 'ac2e2' else '--'
        for ax, values in zip(axes, (angle, 1000*position, force-run['fd'])):
            ax.plot(time, values, style, color=COLORS[mode], label=LABELS[mode])
    for ax, label in zip(axes, (r'$z\;[{}^\circ]$', r'$e_t\;[\mathrm{mm}]$',
                               r'$f-f_d\;[\mathrm{N}]$')):
        ax.set_ylabel(label)
        ax.axhline(0, color='.5', linewidth=0.5, zorder=0)
    axes[0].legend(frameon=False)
    axes[-1].set(xlim=(0, time[-1]), xlabel=r'$t-t_a\;[\mathrm{s}]$')
    save(fig, axes, directory / output, True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('results/ac2e2_iac2e2'))
    parser.add_argument('--figures', type=Path, default=Path('docs/figures/ac2e2_iac2e2'))
    parser.add_argument('--all-plots', action='store_true')
    args = parser.parse_args()
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'mathtext.fontset': 'stix',
                         'legend.fontsize': 7, 'lines.linewidth': 0.9, 'axes.linewidth': 0.6,
                         'pdf.fonttype': 42})
    for mode in METHODS:
        selection = args.root / f'{mode}/locking/nominal/+0.008/5e-05'
        if (selection / f'{mode}_complete.txt').exists():
            signals(load(selection, mode), args.figures / f'{mode}_signals')
    compare_angles(args.root, args.figures)
    compare_locking(args.root, args.figures)
    compare_tracking(args.root, args.figures, 'large-angle', 'large_initial_angle')
    compare_tracking(args.root, args.figures, 'tracking', 'tracking_15deg_100mm')
    if args.all_plots:
        for name, mode, _ in (*cases('paired'), *cases('large-angle'), *cases('tracking')):
            run = args.root / name
            if (run / f'{mode}_complete.txt').exists():
                signals(load(run, mode), run / f'{mode}_signals', preview=False)


if __name__ == '__main__':
    main()
