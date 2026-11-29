#!/usr/bin/env python3
"""Compare matched HFS hybrid runs with FR3 Run 04."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from gazebo_fr3_hfs_cartesian_force_report import chart, read_bag

TOPIC = '/cartesian_hybrid_controller/force_tracking'
SOURCE = Path('data/hybrid_run_04_0/hybrid_run_04_0.mcap')
INITIAL = Path('src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_hybrid_run04_initial.json')
DURATION, RISE, TRAVEL, MOTION = 41.1, 0.1, 0.1, 40.0
KEYS = ('dx', 'dz', 'vx', 'vz', 'fz', 'ux')


def read_trace(path):
    tracking, joints = read_bag(path, TOPIC, (22,), storage_id='mcap')
    stamp, elapsed, target, ref, force, compression, x, z, phase = tracking[:, :9].T
    moving = phase == 2
    assert np.any(moving) and np.all(target[moving] == 3.0)
    assert int(phase[-1]) == 3 and np.all(tracking[-1, 9:16] == 0), path
    assert np.max(abs(compression[moving] - ref[moving])) < 1e-8, path
    first = np.flatnonzero(moving)[0]
    start = np.flatnonzero(moving & (ref > 0.02) & (ref < 2.98) &
                           (elapsed < elapsed[first] + RISE))
    assert len(start) >= 3, path
    fraction = 0.5 - np.sin(np.arcsin(1 - 2 * ref[start] / 3) / 3)
    origin = float(np.median(elapsed[start] - RISE * fraction))
    np.testing.assert_allclose(elapsed[start] - RISE * fraction, origin, atol=1e-6)
    clock_origin = np.median(stamp[phase < 3] - elapsed[phase < 3]) + origin

    t = elapsed - origin
    ref_x, ref_vx, vx, ux = tracking[:, 18:22].T
    ref_dx = ref_x - ref_x[moving][-1] + TRAVEL
    progress = np.clip(t / MOTION, 0.0, 1.0)
    x_path = TRAVEL * progress**3 * (10 + progress * (-15 + 6 * progress))
    np.testing.assert_allclose(ref_dx[moving], x_path[moving], atol=1e-8)
    assert np.all(np.diff(t[moving]) > 0)
    assert t[moving][-1] > 41.0, path
    # Include the last taring sample for interpolation to the reference onset.
    live = phase < 3
    x0, z0 = (np.interp(0.0, t[live], v[live]) for v in (x, z))
    return {
        't': t[live], 'ref_x': ref_dx[live] * 1000,
        'x_error': (x[live] - x0 - ref_dx[live]) * 1000,
        'ref_vx': ref_vx[live] * 1000, 'ref_fz': ref[live], 'uz': -compression[live],
        'x0': x0, 'z0': z0, 'origin': origin, 'clock_origin': clock_origin,
        'tracking': tracking,
        'joint_t': joints[:, 0] - clock_origin, 'joints': joints[:, 1:],
        'terminal_s': float(t[np.flatnonzero(phase == 3)[0]]),
        'dx': (x[live] - x0) * 1000, 'dz': (z[live] - z0) * 1000,
        'vx': vx[live] * 1000, 'vz': tracking[live, 16] * 1000,
        'fz': force[live], 'ux': ux[live],
    }


def add_contact(trace, path, mu):
    model = ET.parse(path / 'fr3_hfs.urdf')
    friction = model.find('.//plugin/friction_mu')
    assert float(friction.text) == mu
    friction.text = '0'
    for tag in ('parameters', 'model_urdf', 'output_file'):
        for element in model.findall(f'.//plugin/{tag}'):
            element.text = Path(element.text).name
    trace['model'] = ET.tostring(model.getroot())
    # Gazebo shutdown can interrupt the last buffered CSV row.
    lines = (path / 'contact.csv').read_text().splitlines(keepends=True)
    if not lines[-1].endswith('\n'):
        lines.pop()
    contact = np.genfromtxt(lines, delimiter=',', names=True)
    t = contact['sim_time_s'] - trace['clock_origin']
    force = contact['force_N']
    assert np.all(np.diff(t) > 0) and np.isfinite(force).all()
    assert t[0] < 0 and t[-1] >= trace['terminal_s'] + 0.15
    touch = np.flatnonzero((t >= 0) & (contact['force_max_N'] > 0))
    assert touch.size and not np.any(contact['force_max_N'][t < 0] > 0)
    trace['contact_t'] = t
    trace['normal'] = force
    trace['contact_start_s'] = float(t[touch[0]])
    trace['physical_peak_N'] = float(np.max(contact['force_max_N'][(t >= 0) & (t <= 1)]))
    if mu:
        fx, fy = contact['friction_x_N'], contact['friction_y_N']
        np.testing.assert_array_less(np.hypot(fx, fy), mu * force + 1e-9)
        assert np.max(abs(fx)) > 0 and np.sum(contact['slip_time_s']) > 0
    else:
        assert 'friction_x_N' not in contact.dtype.names
        fx = np.zeros_like(force)
    trace['friction_x'] = fx


def summaries(traces, names):
    hardware = traces[0]
    last = min(trace['t'][-1] for trace in traces)
    result = {
        'common_tracking_window_s': [0.0, float(last)],
        'sliding_window_s': [5.0, 35.0],
    }
    for name, trace in zip(names, traces):
        t = trace['t']
        impact = (t >= 0) & (t <= 1)
        slide = (t >= 5) & (t <= 35)
        first = np.flatnonzero(impact & (trace['fz'] >= 0.5))[0]
        crossed = np.interp(0.5, trace['fz'][first - 1:first + 1], t[first - 1:first + 1])
        trial = result[name] = {
            'initial_x_mm': trace['x0'] * 1000,
            'initial_z_mm': trace['z0'] * 1000,
            'fz_first_0p5_s': float(crossed),
            'fz_peak_first_second_N': float(np.max(trace['fz'][impact])),
            'dx_at_40_s_mm': float(np.interp(40, t, trace['dx'])),
            'dz_at_40_s_mm': float(np.interp(40, t, trace['dz'])),
            'vx_peak_first_second_mm_s': float(np.max(abs(trace['vx'][impact]))),
            'fz_mean_5_to_35_s_N': float(np.mean(trace['fz'][slide])),
            'ux_median_5_to_35_s_N': float(np.median(trace['ux'][slide])),
            'complete_s': trace['terminal_s'],
        }
        if name == 'hardware':
            continue
        trial['contact_start_s'] = trace['contact_start_s']
        trial['analytic_fz_peak_first_second_N'] = trace['physical_peak_N']
        sliding_contact = (trace['contact_t'] >= 5) & (trace['contact_t'] <= 35)
        trial['analytic_fx_median_5_to_35_s_N'] = float(np.median(trace['friction_x'][sliding_contact]))
        trial['analytic_fz_mean_5_to_35_s_N'] = float(np.mean(trace['normal'][sliding_contact]))
        for window, bounds in (('full', (0.0, last)), ('sliding', (5, 35))):
            select = (hardware['t'] >= bounds[0]) & (hardware['t'] <= bounds[1])
            errors = {key: np.interp(hardware['t'][select], t, trace[key]) - hardware[key][select]
                      for key in KEYS}
            trial[f'{window}_rmse_to_hardware'] = {
                key: float(np.sqrt(np.mean(error**2))) for key, error in errors.items()
            }
            trial[f'{window}_fz_mean_error_N'] = float(np.mean(errors['fz']))
    return result


def plots(output, traces):
    styles = ('k-', 'b--', 'r-', 'm-.')
    labels = (r'$\mathrm{FR3}$', r'$\mu=0$', r'$\mu=0.24$', r'$\mu=0.46$')

    def draw(name, panels):
        chart(output, name, panels, legend_columns=3 if len(traces) == 4 else 4)

    def curves(key, *, window=(-0.03, DURATION), legend=False, time='t'):
        return [(trace[time][select], trace[key][select], style, label if legend else None)
                for trace, style, label in zip(traces, styles, labels)
                if key in trace
                for select in [(trace[time] >= window[0]) & (trace[time] <= window[1])]]

    hardware = traces[0]
    reference = hardware['t'] >= 0

    def command(key):
        return [(hardware['t'][reference], hardware[key][reference], 'k:', r'$\mathrm{ref.}$')]

    draw('run04-motion', [
        (r'$\Delta x\;[\mathrm{mm}]$', curves('dx', legend=True) + command('ref_x')),
        (r'$\Delta x-\Delta x_d\;[\mathrm{mm}]$', curves('x_error')),
        (r'$\Delta z\;[\mathrm{mm}]$', curves('dz')),
        (r'$v_x\;[\mathrm{mm/s}]$', curves('vx') + command('ref_vx')),
        (r'$v_z\;[\mathrm{mm/s}]$', curves('vz')),
    ])
    draw('run04-force', [
        (r'$\hat F_z\;[\mathrm{N}]$', curves('fz', legend=True) + command('ref_fz')),
        (r'$u_x\;[\mathrm{N}]$', curves('ux')),
        (r'$u_z\;[\mathrm{N}]$', curves('uz')),
        (r'$F_{t,x}\;[\mathrm{N}]$', curves('friction_x', time='contact_t')),
    ])
    draw('run04-impact', [
        (r'$\hat F_z\;[\mathrm{N}]$', curves('fz', window=(-0.03, 1.0), legend=True)),
        (r'$v_x\;[\mathrm{mm/s}]$', curves('vx', window=(-0.03, 1.0))),
        (r'$v_z\;[\mathrm{mm/s}]$', curves('vz', window=(-0.03, 1.0))),
    ])
    grid = np.linspace(0.0, DURATION, 2200)
    for start, name, symbol, unit, scale in (
            (0, 'joint-position', 'q', r'\mathrm{deg}', 180 / np.pi),
            (7, 'joint-speed', r'\dot q', r'\mathrm{rad/s}', 1.0),
            (14, 'joint-effort', r'\tau', r'\mathrm{N\,m}', 1.0)):
        draw(f'run04-{name}', [
            (rf'${symbol}_{joint + 1}\;[{unit}]$',
             [(grid, scale * np.interp(grid, trace['joint_t'], trace['joints'][:, start + joint]),
               style, label if joint == 0 else None)
              for trace, style, label in zip(traces, styles, labels)])
            for joint in range(7)
        ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path, help='Directory containing mu000 and mu024 runs')
    parser.add_argument('--figures', type=Path, help='Override the comparison plot directory')
    parser.add_argument('--include-mu046', action='store_true', help='Also compare the completed mu046 run')
    args = parser.parse_args()

    initial = json.loads(INITIAL.read_text())
    assert hashlib.sha256(SOURCE.read_bytes()).hexdigest() == initial['source_sha256']
    hardware = read_trace(SOURCE)
    np.testing.assert_allclose(hardware['origin'], initial['source_reference_start_s'], atol=1e-6)
    before_reference = ((hardware['joint_t'] >= -initial['sample_window_before_reference_s']) &
                        (hardware['joint_t'] < 0))
    assert np.count_nonzero(before_reference) == initial['sample_count']
    np.testing.assert_allclose(np.median(hardware['joints'][before_reference, :7], axis=0),
                               initial['q_initial_rad'], rtol=0, atol=1e-8)
    traces = [hardware]
    cases = [('mu000', 0.0), ('mu024', 0.24)]
    if args.include_mu046:
        cases.append(('mu046', 0.46))
    for name, mu in cases:
        run = args.results / name
        trace = read_trace(run / 'bag')
        add_contact(trace, run, mu)
        traces.append(trace)
    assert all(trace['model'] == traces[1]['model'] for trace in traces[2:])
    for filename in ('fr3_hfs.world.sdf', 'fr3_hfs_controllers.yaml'):
        baseline = (args.results / 'mu000' / filename).read_bytes()
        assert all((args.results / name / filename).read_bytes() == baseline for name, _ in cases[1:])

    result = json.dumps(summaries(traces, ['hardware', *(name for name, _ in cases)]), indent=2)
    suffix = '-with-mu046' if args.include_mu046 else ''
    (args.results / f'comparison{suffix}.json').write_text(result + '\n')
    figures = args.figures or args.results / f'figures{suffix}'
    figures.mkdir(parents=True, exist_ok=True)
    plots(figures, traces)
    print(result)


if __name__ == '__main__':
    main()
