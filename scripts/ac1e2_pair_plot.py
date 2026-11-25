#!/usr/bin/env python3
"""Make IEEE-sized figures for the AC1E2–IAC1E2 comparison."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from ac1e2_verify import angle_rad, at
from fic1_compare import load


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--figures', type=Path, required=True)
    args = parser.parse_args()
    args.figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'text.usetex': True, 'font.family': 'serif', 'font.size': 8,
                         'legend.fontsize': 7, 'lines.linewidth': 0.9,
                         'axes.linewidth': 0.6, 'savefig.dpi': 300})

    def read(mode, initial):
        run = args.root / f'{mode}_{initial}deg' / 'gazebo'
        g, c = (load(run / f'{mode}_{name}.csv') for name in ('controller', 'contact'))
        return g, np.interp(g['sim_time_s'], c['sim_time_s'], c['force_N'])

    def save(fig, axes, basename, xmax):
        for ax in np.atleast_1d(axes):
            ax.set_xlim(0, xmax)
            ax.grid(alpha=0.3, linewidth=0.3)
        np.atleast_1d(axes)[-1].set_xlabel(r'$t\;[\mathrm{s}]$')
        fig.tight_layout(pad=0.6)
        for ext in ('pdf', 'png'):
            fig.savefig(args.figures / f'{basename}.{ext}')
        plt.close(fig)

    modes = [('ac1e2', r'$\mathrm{AC1E2}$', '-'), ('iac1e2', r'$\mathrm{IAC1E2}$', '--')]
    fig, ax = plt.subplots(figsize=(3.5, 2.05))
    for mode, label, style in modes:
        g, _ = read(mode, 20)
        ax.plot(g['time_s'], np.rad2deg(angle_rad(g, mode)), style, label=label)
    ax.axhspan(-1, 1, color='0.88', zorder=0, label=r'$\pm1^\circ$')
    ax.set_ylabel(r'$z\;[{}^\circ]$')
    ax.legend(frameon=False)
    save(fig, ax, 'negative_initial_angle', 6)

    base, force_base = read('fic1', 0)
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 4.4), sharex=True)
    for mode, label, style in modes:
        g, force = read(mode, 0)
        t = g['time_s']
        axes[0].plot(t, np.rad2deg(angle_rad(g, mode)), style, label=label)
        axes[1].plot(t, g['force_measured_N'], style, label=label)
        axes[2].plot(t, force-np.interp(t, base['time_s'], force_base), style, label=label)
    axes[1].plot(base['time_s'], at(base['time_s'], base, 'force_measured_N'), ':', color='0.2',
                 label=r'$\mathrm{FIC1}$')
    for ax, label in zip(axes, (r'$z\;[{}^\circ]$', r'$f_m\;[\mathrm{N}]$',
                                r'$f-f_{\mathrm{FIC1}}\;[\mathrm{N}]$')):
        ax.set_ylabel(label)
        ax.axvline(1, color='0.75', linewidth=0.6)
    axes[0].legend(frameon=False)
    axes[1].legend(frameon=False, ncol=3, loc='best')
    save(fig, axes, 'zero_initial_angle', 6)


if __name__ == '__main__':
    main()
