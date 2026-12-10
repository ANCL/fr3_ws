"""Replot the intrinsic-reference MATLAB traces for the manuscript."""

from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUTPUT = Path(__file__).resolve().parents[2] / "results" / "matlab" / "iac2e2"
DATA = OUTPUT / "data"
HERE = OUTPUT / "figures"
plt.rcParams.update({
    'text.usetex': True, 'font.family': 'serif', 'font.size': 8,
    'axes.linewidth': .6, 'legend.fontsize': 7,
    'lines.linewidth': 1.0, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
})


def plot_comparison(filename, cases):
    fig, axes = plt.subplots(3, 1, figsize=(3.45, 3.25), sharex=True)
    fig.subplots_adjust(left=.19, right=.975, top=.98, bottom=.13, hspace=.16)
    for ax, label in zip(axes, [r'$e_t\;(\mathrm{mm})$', r'$f-f_d\;(\mathrm{N})$',
                                r'$z\;({}^\circ)$']):
        ax.set_ylabel(label)
        ax.grid(color='.9', linewidth=.45)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set(xlim=(0, 6), xticks=range(7))
    axes[-1].set_xlabel(r'$t\;(\mathrm{s})$')
    for name, label, color, style in cases:
        trace = np.genfromtxt(DATA / f'{name}.csv', names=True, delimiter=',')
        np.testing.assert_allclose(trace['time_s'], np.linspace(0, 16, 8001),
                                   atol=1e-12, rtol=0)
        trace = trace[trace['time_s'] <= 6]
        signals = [1000*trace['error_m'], trace['force_N']-10, np.rad2deg(trace['z_rad'])]
        for ax, values in zip(axes, signals):
            assert np.isfinite(values).all(), name
            ax.plot(trace['time_s'], values, style, color=color, label=label)
    axes[0].legend(loc='upper right', frameon=False)
    fig.savefig(HERE / filename)
    plt.close(fig)


if __name__ == '__main__':
    HERE.mkdir(parents=True, exist_ok=True)
    plot_comparison('rigid_comparison_u1.pdf', [
        ('track_iac_k0', r'IAC, $k_f=0$', '#28618e', '-'),
        ('track_iac_k2', r'IAC, $k_f=2$', '#ac6231', '--'),
    ])
    plot_comparison('rigid_parameter_locking_u1.pdf', [
        ('lock_fic', 'FIC', '#28618e', '-'),
        ('lock_iac', 'IAC', '#26816c', '--'),
        ('lock_ac', 'AC', '#ac6231', '-.'),
    ])
