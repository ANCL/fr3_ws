#!/usr/bin/env python3
"""Generate HFS force-estimate sensitivity profiles from the Run 04 telemetry."""

import argparse
import json
from pathlib import Path

import numpy as np

from gazebo_fr3_hfs_hybrid_run04_comparison import SOURCE, read_trace

RUNS = ('baseline', 'tare_bias', 'bias', 'drift', 'fluctuation')
ONSET_S = 1.5
WINDOW_S = (5.0, 35.0)


def generate(output, baseline):
    real = read_trace(SOURCE)
    sim = read_trace(baseline)
    use = (real['t'] >= WINDOW_S[0]) & (real['t'] <= WINDOW_S[1])
    time = real['t'][use]
    residual = real['fz'][use] - np.interp(time, sim['t'], sim['fz'])
    assert time.size > 2 and np.all(np.diff(time) > 0)
    centered_time = time - time.mean()
    slope, bias = np.polyfit(centered_time, residual, 1)
    fluctuation = residual - (bias + slope * centered_time)
    before_ramp = real['t'] < -0.02
    tare_bias = np.median(real['fz'][before_ramp])
    assert np.isfinite(tare_bias) and np.isclose(np.mean(fluctuation), 0.0)

    # Reverse at the end of the measured window to keep the replay continuous.
    duration = time[-1] - time[0]
    elapsed = np.arange(0.0, 46.0, 0.02)
    age = np.maximum(elapsed - ONSET_S, 0.0)
    replay_time = duration - np.abs(age % (2 * duration) - duration)
    fade = np.minimum(age / 0.1, 1.0)
    replay = fade * np.interp(replay_time, time - time[0], fluctuation)
    profiles = {
        'tare_bias': [[0.0, tare_bias]],
        'bias': [[0.0, 0.0], [ONSET_S, 0.0], [ONSET_S + 0.1, bias]],
        'drift': [[0.0, 0.0], [ONSET_S, 0.0], [46.0, slope * (46.0 - ONSET_S)]],
        'fluctuation': np.column_stack((elapsed, replay)),
    }
    output.mkdir(parents=True, exist_ok=True)
    for name, profile in profiles.items():
        np.savetxt(output / f'{name}.txt', profile, fmt='%.12g')
    calibration = {
        'real_bag': str(SOURCE),
        'simulation_bag': str(baseline),
        'fit_window_s': WINDOW_S,
        'onset_after_activation_s': ONSET_S,
        'tare_bias_N': float(tare_bias),
        'post_tare_bias_N': float(bias),
        'drift_N_s': float(slope),
        'detrended_residual_std_N': float(np.std(fluctuation, ddof=1)),
        'detrended_residual_min_max_N': [float(fluctuation.min()), float(fluctuation.max())],
        'fit_samples': int(time.size),
    }
    (output / 'calibration.json').write_text(json.dumps(calibration, indent=2) + '\n')
    return calibration


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--baseline', type=Path,
                        default=Path('results/hfs-hybrid-run04-friction/mu046/bag'))
    args = parser.parse_args()
    print(json.dumps(generate(args.output, args.baseline), indent=2))
