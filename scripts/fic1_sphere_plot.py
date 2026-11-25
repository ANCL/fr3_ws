#!/usr/bin/env python3
"""LaTeX/IEEE-sized sphere-contact curves and a replay of measured joint states."""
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
from fic1_sphere_verify import kinematics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--figures', type=Path)
    parser.add_argument('--curves-only', action='store_true', help='Skip the scene, replay and supplemental curves')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--ode', type=Path, help='Plot the IAC1 run and this MATLAB reference')
    mode.add_argument('--iac1e2', action='store_true', help='Plot IAC1E2 Gazebo signals')
    mode.add_argument('--ac1e2', action='store_true', help='Plot AC1E2 Gazebo signals')
    mode.add_argument('--iac1e2-ode', type=Path, help='Plot the IAC1E2 run and its loaded MATLAB reference')
    mode.add_argument('--fic2a3', action='store_true', help='Plot FIC2A3 with tool pitch tracking')
    args = parser.parse_args()
    ode_path = args.iac1e2_ode or args.ode
    ode = load(ode_path) if ode_path else None
    iac1e2 = args.iac1e2 or args.iac1e2_ode is not None
    adaptive = iac1e2 or args.ac1e2 or ode is not None
    prefix = 'fic2a3' if args.fic2a3 else 'ac1e2' if args.ac1e2 else 'iac1e2' if iac1e2 else 'iac1' if args.ode else 'fic1'
    case = f'{prefix}_fr3_20deg' if prefix != 'fic1' else 'fic1_spherical_tool'
    if args.iac1e2_ode:
        case += '_comparison'
    args.figures = args.figures or Path('docs/figures') / case
    args.figures.mkdir(parents=True, exist_ok=True)
    g, c = load(args.run/f'{prefix}_controller.csv'), load(args.run/f'{prefix}_contact.csv')
    config = json.loads((args.run/f'{prefix}_run_config.json').read_text())
    t = g['time_s']; plane = config['plane_z']; radius = config['tool']['radius']; target_z = plane+radius
    force = np.interp(g['sim_time_s'], c['sim_time_s'], c['force_N'])
    plt.rcParams.update({'text.usetex': True, 'font.family': 'serif', 'font.size': 8, 'axes.labelsize': 8,
        'legend.fontsize': 7, 'xtick.labelsize': 7, 'ytick.labelsize': 7, 'lines.linewidth': 0.9,
        'axes.linewidth': 0.6, 'savefig.dpi': 300, 'pdf.fonttype': 42})
    files = []
    def output(name):
        return args.figures / (f'{prefix}_{name}' if prefix != 'fic1' else name)

    def save(fig, name):
        fig.tight_layout(pad=0.6)
        for ext in ('png', 'pdf'):
            path = output(f'{name}.{ext}'); fig.savefig(path); files.append(str(path))
        plt.close(fig)
    def axis(ax, label):
        ax.set(xlim=(0, 36), xlabel=r'$t\;[\mathrm{s}]$', ylabel=label)
        ax.grid(alpha=0.3, linewidth=0.3)
    if iac1e2 or args.ac1e2:
        fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.8))
        for ax, coord, scale, label in [
                (axes[0], 'x', 1e3, r'$e_{p,x}\;[\mathrm{mm}]$'),
                (axes[1], 'z', 1e6, r'$e_{p,z}\;[\mathrm{\mu m}]$')]:
            ax.plot(t, scale*(g[f'pd{coord}_m']-g[f'p{coord}_m']))
            axis(ax, label)
        save(fig, 'position_error')
    for name, columns, refs, labels in [
        ('position', ['px_m', 'pz_m'], ['pdx_m', 'pdz_m'],
         [r'$p_{b,x}\;[\mathrm{m}]$', rf'$(p_{{b,z}}-{target_z:.3f})\;[\mathrm{{\mu m}}]$']),
        ('velocity', ['vx_mps', 'vz_mps'], ['vdx_mps', 'vdz_mps'],
         [r'$\dot p_{b,x}\;[\mathrm{m/s}]$', r'$\dot p_{b,z}\;[\mathrm{mm/s}]$'])]:
        fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.8))
        for ax, col, ref, label in zip(axes, columns, refs, labels):
            scale, offset = (1e6, target_z) if col=='pz_m' else (1e3, 0) if col=='vz_mps' else (1, 0)
            ax.plot(t, (g[col]-offset)*scale, label=r'$\mathrm{Gazebo}$')
            ax.plot(t, (g[ref]-offset)*scale, '--', label=r'$\mathrm{Reference}$')
            if ode is not None:
                height_shift = radius if args.ode and col == 'pz_m' else 0
                ax.plot(ode['time_s'], (ode[col]+height_shift-offset)*scale, ':',
                        label=r'$\mathrm{MATLAB}$', zorder=4)
            axis(ax, label)
        axes[0].legend(frameon=False, ncol=3 if ode is not None else 2); save(fig, name)
    if args.fic2a3:
        fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.8))
        for ax, actual, reference, label in [
                (axes[0], 'psi_rad', 'psi_d_rad', r'$\psi\;[{}^\circ]$'),
                (axes[1], 'dpsi_radps', 'dpsi_d_radps', r'$\dot\psi\;[{}^\circ/\mathrm{s}]$')]:
            ax.plot(t, np.rad2deg(g[actual]), label=r'$\mathrm{Gazebo}$')
            ax.plot(t, np.rad2deg(g[reference]), '--', label=r'$\mathrm{Reference}$')
            axis(ax, label)
        axes[0].legend(frameon=False, ncol=2); save(fig, 'pitch')
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 3.4))
    for ax in axes:
        ax.fill_between(c['sim_time_s']-g['sim_time_s'][0], c['force_min_N'], c['force_max_N'],
                        step='pre', alpha=0.2, color='#1764a0', label=r'$f_{\min/\max}$')
        ax.plot(t, force, label=r'$f_{\mathrm{contact}}$')
        if adaptive:
            ax.plot(t, g['force_measured_N'], '--', label=r'$f_m$')
            if ode is not None:
                ax.plot(ode['time_s'], ode['force_N'], ':', label=r'$f_{\mathrm{ODE}}$')
        else:
            ax.plot(t, g['wrench_z'], '--', label=r'$\hat f_O$')
            ax.plot(t, g['force_command_N'], '-.', label=r'$f_c$')
        ax.axhline(10, color='k', linestyle=':', label=r'$f_d$')
        axis(ax, r'$f\;[\mathrm{N}]$')
    axes[0].set(title=r'$0\leq t\leq36\,\mathrm{s}$')
    if args.fic2a3 or iac1e2 or args.ac1e2:
        axes[0].set_ylim(min(9.5, float(c['force_min_N'].min())-0.05),
                        max(10.5, float(c['force_max_N'].max())+0.05))
    elif ode is None:
        axes[0].set_ylim(9.5, 10.5)
    else:
        axes[0].set_ylim(min(9.5, float(force.min())-0.05), max(10.5, float(ode['force_N'].max())+0.05))
    axes[0].legend(frameon=False, ncol=3, fontsize=6 if ode is not None else None)
    axes[1].set(xlim=(0, 2), title=r'$0\leq t\leq2\,\mathrm{s}$'); save(fig, 'contact_force')
    channels = [('upx', r'$u_x\;[\mathrm{m/s^2}]$'), ('upz', r'$u_z\;[\mathrm{m/s^2}]$')]
    if args.fic2a3:
        channels += [('upsi_radps2', r'$u_\psi\;[\mathrm{rad/s^2}]$')]
    if adaptive:
        channels += [('force_x_command_N', r'$F_{c,x}\;[\mathrm{N}]$'),
                     ('force_z_command_N', r'$F_{c,z}\;[\mathrm{N}]$')]
    fig, axes = plt.subplots(len(channels), 1, figsize=(3.5, 1.4*len(channels)))
    for ax, (col, label) in zip(axes, channels):
        ax.plot(t, g[col], label=r'$\mathrm{Gazebo}$')
        if args.iac1e2_ode:
            ax.plot(ode['time_s'], ode[col], ':', label=r'$\mathrm{MATLAB}$', zorder=4)
        axis(ax, label)
    if args.iac1e2_ode:
        axes[0].legend(frameon=False, ncol=2)
    save(fig, 'control_input')
    if adaptive:
        fig, axes = plt.subplots(2, 1, figsize=(3.5, 3.4))
        angle_channels = ([('hat_theta_rad', r'$\hat\theta_A$', '-')] if args.ac1e2 else
                          [('bar_theta_rad', r'$\bar\theta$', '-'),
                           ('hat_theta_rad', r'$\hat\theta$', '--'), ('beta_rad', r'$\beta$', '-.')])
        for ax in axes:
            for column, label, style in angle_channels:
                ax.plot(t, np.rad2deg(g[column]), style, label=label)
            if ode is not None:
                ax.plot(ode['time_s'], np.rad2deg(ode['bar_theta_rad']), ':',
                        label=r'$\bar\theta_{\mathrm{ODE}}$', zorder=4)
            axis(ax, r'$\mathrm{Angle}\;[{}^\circ]$')
        axes[0].legend(frameon=False, ncol=4 if ode is not None else 3)
        axes[1].set_xlim(0, 3)
        save(fig, 'adaptation')
    for name, joint_column, symbol, unit in [('joint_position', 'q', 'q', r'\mathrm{rad}'),
        ('joint_velocity', 'dq', r'\dot q', r'\mathrm{rad/s}'), ('joint_torque', 'tau', r'\tau', r'\mathrm{N\,m}')]:
        fig, axes = plt.subplots(4, 2, figsize=(7.16, 5.6))
        for i, ax in enumerate(axes.flat[:7], 1):
            ax.plot(t, g[f'{joint_column}{i}'], label=rf'${symbol}_{{c,{i}}}$' if joint_column=='tau' else rf'${symbol}_{i}$')
            if joint_column=='tau':
                ax.plot(t, g[f'total{i}'], '--', label=rf'$\tau_{{\mathrm{{total}},{i}}}$')
            if args.iac1e2_ode and i in (2, 4):
                ode_col = 'total' if joint_column=='tau' else joint_column
                ax.plot(ode['time_s'], ode[f'{ode_col}{i}'], ':', label=r'$\mathrm{MATLAB}$', zorder=4)
            if joint_column=='tau' or (args.iac1e2_ode and i in (2, 4)):
                ax.legend(frameon=False)
            axis(ax, rf'${symbol}_{i}\;[{unit}]$')
        axes.flat[7].set_visible(False); save(fig, name)
    if args.curves_only:
        return
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.8))
    for i in ((1, 3, 5, 7) if args.fic2a3 else (1, 3, 5, 6, 7)):
        axes[0].plot(t, 1e3*(g[f'q{i}']-g[f'q{i}'][0]), label=rf'$e_{{q,{i}}}$')
    axis(axes[0], r'$e_q\;[\mathrm{mrad}]$')
    axes[0].legend(frameon=False, ncol=3 if ode is not None else 5)
    axes[1].plot(t, g['sigma']); axis(axes[1], r'$\sigma_{\min}(A)$'); save(fig, 'posture')
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.8))
    axes[0].plot(t, 1e6*(target_z-g['pz_m'])); axis(axes[0], r'$\delta\;[\mathrm{\mu m}]$')
    axes[1].plot(t, 1e3*np.interp(g['sim_time_s'], c['sim_time_s'], c['stem_clearance_min_m']), label=r'$g_{\mathrm{stem}}$')
    axes[1].plot(t, 1e3*np.interp(g['sim_time_s'], c['sim_time_s'], c['flange_z_m']-plane), '--', label=r'$g_{\mathrm{flange}}$')
    axis(axes[1], r'$g\;[\mathrm{mm}]$'); axes[1].legend(frameon=False, ncol=2); save(fig, 'clearance')

    times = np.linspace(0, 36, 121)
    replay = np.empty(len(times), dtype=g.dtype)
    for col in g.dtype.names:
        replay[col] = np.interp(times, t, g[col])
    _, frames, centers = kinematics(args.run, replay, prefix)
    points = np.stack([frames[f'fr3_link{i}'][:, :3, 3] for i in range(9)], axis=1)
    fk_error = max(float(np.abs(centers[:, index]-replay[col]).max()) for index, col in [(0, 'px_m'), (2, 'pz_m')])
    assert fk_error < 1e-7
    fig = plt.figure(figsize=(6.4, 4.8)); ax = fig.add_subplot(projection='3d')
    ax.set(xlim=(-0.1, 0.85), ylim=(-0.3, 0.3), zlim=(0, 0.9),
           xlabel=r'$x_b\;[\mathrm{m}]$', ylabel=r'$y_b\;[\mathrm{m}]$', zlabel=r'$z_b\;[\mathrm{m}]$')
    ax.view_init(20, -60)
    xx, yy = np.meshgrid([0.25, 0.95], [-0.225, 0.225]); ax.plot_surface(xx, yy, xx*0+plane, alpha=0.25, color='#429aab')
    ax.plot([0.45, 0.75], [0, 0], [plane, plane], '--', color='#b34b17')
    arm, = ax.plot([], [], [], 'o-', linewidth=4, color='#1764a0', markersize=5)
    stem, = ax.plot([], [], [], '-', linewidth=4, color='#888888')
    label = ax.text2D(0.04, 0.93, '', transform=ax.transAxes, usetex=False)
    u, v = np.meshgrid(np.linspace(0, 2*np.pi, 20), np.linspace(0, np.pi, 12))
    sphere = radius*np.stack([np.cos(u)*np.sin(v), np.sin(u)*np.sin(v), np.cos(v)])
    surface = [None]
    def frame(k):
        arm.set_data_3d(*points[k].T); stem.set_data_3d(*np.stack([points[k, -1], centers[k]]).T)
        if surface[0] is not None:
            surface[0].remove()
        surface[0] = ax.plot_surface(*(sphere+centers[k, :, None, None]), color='#cf792c')
        label.set_text(rf'$t={times[k]:.1f}\;\mathrm{{s}}$')
        return arm, stem, label
    frame(60); fig.savefig(output('scene.png'), dpi=180)
    animation = FuncAnimation(fig, frame, frames=len(times), interval=100, blit=False)
    temporary = output('motion.tmp.gif'); path = output('motion.gif')
    animation.save(temporary, writer=PillowWriter(fps=10)); temporary.replace(path); plt.close(fig)
    with Image.open(path) as im:
        for i in range(im.n_frames):
            im.seek(i); im.load()
        assert im.n_frames == 121
        media = {'frames': im.n_frames, 'size': list(im.size), 'playback_speed': 3,
                 'kinematics_max_error_m': fk_error, 'source': str(args.run), 'figures': files}
    output('media_validation.json').write_text(json.dumps(media, indent=2)+'\n')
    print(json.dumps(media, indent=2))


if __name__ == '__main__':
    main()
