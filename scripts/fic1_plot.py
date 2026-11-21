#!/usr/bin/env python3
"""Create TCST-sized vector plots and an animation from measured Gazebo states."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from PIL import Image

from fic1_compare import load


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('results/fic1_fr3_20deg'))
    parser.add_argument('--figures', type=Path, default=Path('docs/figures/fic1_fr3_20deg'))
    args = parser.parse_args()
    out = args.figures
    out.mkdir(parents=True, exist_ok=True)
    g = load(args.root / 'gazebo/fic1_controller.csv')
    c = load(args.root / 'gazebo/fic1_contact.csv')
    o = load(args.root / 'reference/fic1_ode.csv')
    tg, to = g['time_s'], o['time_s']
    force = np.interp(g['sim_time_s'], c['sim_time_s'], c['force_N'])
    plt.rcParams.update({'text.usetex': True, 'font.family': 'serif', 'font.size': 8,
        'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
        'lines.linewidth': 0.9, 'axes.linewidth': 0.6, 'savefig.dpi': 300, 'pdf.fonttype': 42})
    blue, orange = '#1764a0', '#b34b17'
    files = []

    def save(fig, name):
        fig.tight_layout(pad=0.6)
        for suffix in ('pdf', 'png'):
            path = out / f'fic1_{name}.{suffix}'
            fig.savefig(path)
            files.append(str(path))
        plt.close(fig)

    def format_axis(ax, ylabel):
        ax.set(xlim=(0, 36), xlabel=r'$t\;[\mathrm{s}]$', ylabel=ylabel)
        ax.grid(True, linewidth=0.3, alpha=0.4)

    def paired(name, columns, labels, scale=1, reference=False):
        fig, axes = plt.subplots(len(columns), 1, figsize=(3.5, 1.35 * len(columns)), squeeze=False)
        for ax, col, label in zip(axes[:, 0], columns, labels):
            factor = 1e6 if col == 'pz_m' else scale
            offset = 0.2 if col == 'pz_m' else 0
            ax.plot(tg, (g[col] - offset) * factor, color=blue, label=r'$\mathrm{Gazebo}$')
            ax.plot(to[::10], (o[col][::10] - offset) * factor, '--', color=orange, label=r'$\mathrm{ODE}$')
            if reference:
                refcol = {'px_m': 'pdx_m', 'pz_m': 'pdz_m', 'vx_mps': 'vdx_mps', 'vz_mps': 'vdz_mps'}[col]
                ax.plot(to, (o[refcol] - offset) * factor, ':', color='0.25', label=r'$\mathrm{Reference}$')
            format_axis(ax, label)
        axes[0, 0].legend(loc='best', ncol=3 if reference else 2, frameon=False)
        save(fig, name)

    paired('position', ['px_m', 'pz_m'], [r'$p_x\;[\mathrm{m}]$', r'$(p_z-0.200)\;[\mathrm{\mu m}]$'], reference=True)
    paired('velocity', ['vx_mps', 'vz_mps'], [r'$\dot p_x\;[\mathrm{m/s}]$', r'$\dot p_z\;[\mathrm{m/s}]$'], reference=True)
    paired('acceleration_command', ['upx_mps2', 'upz_mps2'], [r'$u_{p,x}\;[\mathrm{m/s^2}]$', r'$u_{p,z}\;[\mathrm{m/s^2}]$'])
    paired('cartesian_force', ['Fx_N', 'Fz_N'], [r'$F_x\;[\mathrm{N}]$', r'$F_z\;[\mathrm{N}]$'])
    paired('joint_position', ['q2_rad', 'q4_rad'], [r'$q_2\;[\mathrm{rad}]$', r'$q_4\;[\mathrm{rad}]$'])
    paired('joint_velocity', ['dq2_radps', 'dq4_radps'], [r'$\dot q_2\;[\mathrm{rad/s}]$', r'$\dot q_4\;[\mathrm{rad/s}]$'])
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.7))
    for ax, i in zip(axes, (2, 4)):
        ax.plot(tg, g[f'tau{i}_Nm'], color=blue, label=r'$\tau_{\mathrm{cmd}}$')
        ax.plot(tg, g[f'effort{i}_Nm'], color='0.4', linestyle=':', label=r'$\tau_{\mathrm{trans}}$')
        ax.plot(to[::10], o[f'tau{i}_Nm'][::10], '--', color=orange, label=r'$\tau_{\mathrm{ODE}}$')
        format_axis(ax, rf'$\tau_{i}\;[\mathrm{{N\,m}}]$')
    axes[0].legend(ncol=3, frameon=False)
    save(fig, 'joint_torque')
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.7))
    axes[0].plot(tg, force, color=blue, label=r'$f_{\mathrm{Gazebo}}$')
    axes[0].axhline(10, color=orange, linestyle='--', label=r'$f_{\mathrm{ODE}}=f_d$')
    format_axis(axes[0], r'$f\;[\mathrm{N}]$')
    axes[0].legend(ncol=2, frameon=False)
    axes[1].plot(tg, force - 10, color=blue)
    format_axis(axes[1], r'$f-f_d\;[\mathrm{N}]$')
    axes[1].set_xlim(0, 0.1)
    save(fig, 'contact_force')

    fig, axes = plt.subplots(2, 2, figsize=(7.16, 4.0))
    axes[0, 0].plot(tg, (g['pdx_m'] - g['px_m']) * 1000, color=blue, label=r'$\mathrm{Gazebo}$')
    axes[0, 0].plot(to, (o['pdx_m'] - o['px_m']) * 1000, '--', color=orange, label=r'$\mathrm{ODE}$')
    format_axis(axes[0, 0], r'$e_t\;[\mathrm{mm}]$')
    axes[0, 0].legend(frameon=False)
    axes[0, 1].plot(tg, (g['px_m'] - np.interp(tg, to, o['px_m'])) * 1000, color=blue)
    format_axis(axes[0, 1], r'$p_x^{\mathrm{Gazebo}}-p_x^{\mathrm{ODE}}\;[\mathrm{mm}]$')
    axes[1, 0].plot(tg, force, color=blue)
    axes[1, 0].axhline(10, color=orange, linestyle='--')
    format_axis(axes[1, 0], r'$f\;[\mathrm{N}]$')
    axes[1, 1].plot(tg, (0.2 - g['pz_m']) * 1e6, color=blue)
    format_axis(axes[1, 1], r'$\delta\;[\mathrm{\mu m}]$')
    save(fig, 'comparison')

    # Render the simulated joint states; this preview is a measured-trajectory reconstruction.
    a1 = np.arctan2(0.316, 0.0825)
    a2 = np.arctan2(0.472, 0.0245)
    l1, l2 = np.hypot(0.316, 0.0825), np.hypot(0.472, 0.0245)
    times = np.linspace(0, 36, 361)
    q2 = np.interp(times, tg, g['q2_rad']); q4 = np.interp(times, tg, g['q4_rad'])
    shoulder = np.array([0, 0.333])
    elbow = shoulder + l1 * np.column_stack([np.cos(a1 - q2), np.sin(a1 - q2)])
    tip = elbow + l2 * np.column_stack([np.cos(a2 - q2 + q4), np.sin(a2 - q2 + q4)])
    fig, ax = plt.subplots(figsize=(5.2, 4.2))
    ax.set(xlim=(-0.12, 0.88), ylim=(-0.05, 0.9), aspect='equal',
           xlabel=r'$x_b\;[\mathrm{m}]$', ylabel=r'$z_b\;[\mathrm{m}]$')
    ax.grid(True, linewidth=0.3, alpha=0.4)
    ax.plot([0.32, 0.85], [0.2, 0.2], color='0.4', linewidth=2)
    ax.plot([0, 0], [0, 0.333], color='0.25', linewidth=7)
    arm, = ax.plot([], [], 'o-', color=blue, linewidth=5, markersize=7, label=r'$\mathrm{Gazebo\ state}$')
    trace, = ax.plot([], [], color=orange, linewidth=1)
    target, = ax.plot([], [], 'x', color=orange, markersize=8, label=r'$p_d$')
    reaction, = ax.plot([], [], color='#397849', linewidth=2, label=r'$f n$')
    title = ax.set_title('')
    title.set_usetex(False)
    ax.legend(loc='upper right', frameon=False)
    fig.tight_layout()
    fig.subplots_adjust(left=0.15, right=0.97, bottom=0.16, top=0.90)

    def frame(k):
        arm.set_data([0, elbow[k, 0], tip[k, 0]], [0.333, elbow[k, 1], tip[k, 1]])
        trace.set_data(tip[:k+1, 0], tip[:k+1, 1])
        target.set_data([np.interp(times[k], tg, g['pdx_m'])], [0.2])
        f = np.interp(times[k], tg, force)
        reaction.set_data([tip[k, 0], tip[k, 0]], [tip[k, 1], tip[k, 1] + 0.008 * f])
        title.set_text(rf'$\mathrm{{FIC1\ FR3}}\quad t={times[k]:.1f}\,\mathrm{{s}}\quad f={f:.3g}\,\mathrm{{N}}$')
        return arm, trace, target, reaction, title

    frame(180)
    fig.savefig(out / 'fic1_scene.png', dpi=150)
    animation_path = out / 'fic1_motion.gif'
    FuncAnimation(fig, frame, frames=len(times), blit=False).save(animation_path, writer=PillowWriter(fps=10), dpi=100)
    plt.close(fig)
    with Image.open(animation_path) as gif:
        assert gif.n_frames == len(times)
        media = {'frames': gif.n_frames, 'size': gif.size, 'frame_duration_ms': gif.info['duration'],
                 'source': 'Gazebo q2/q4 and contact force; reconstructed planar geometry', 'plots': files}
    (out / 'fic1_media_validation.json').write_text(json.dumps(media, indent=2) + '\n')
    print(f'Created {len(files)//2} PDF/PNG plot pairs, scene and {len(times)}-frame animation in {out}')


if __name__ == '__main__':
    main()
