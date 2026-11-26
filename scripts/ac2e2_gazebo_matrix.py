#!/usr/bin/env python3
"""Run the spherical-tool intrinsic experiments with the common Gazebo runner."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys

from fic1_run import INITIAL_JOINT_TOLERANCE_RAD, initial_pose_error, last_sample_time

RUNNER = Path(__file__).with_name('fic1_run.py')
METHODS = ('ac2e2', 'iac2e2')
SCAN_MM = (-150, -120, -90, -65, -40, 0, 20, 40, 75, 110)
SETTINGS = RUNNER.parents[1] / 'src/fr3_hmfc/config/ac2e2-paired-cases.json'


def cases(stage):
    if stage == 'scan':
        for mm in SCAN_MM:
            yield f'scan/{mm:+04d}mm', 'fic2', {'intrinsic_setpoint_m': mm/1000}
        return
    settings = json.loads(SETTINGS.read_text())
    points = settings['setpoints_m']
    gains = settings['gains']
    if stage == 'probes':
        for name, x in points.items():
            for angle in (-0.25, 0.25, -0.125, 0.125):
                yield f'probes/{name}/{angle:+g}', 'fic2', {
                    'intrinsic_setpoint_m': x, 'initial_angle_deg': angle}
        return
    if stage == 'calibration':
        for angle in (-0.25, 0.25):
            for mode in METHODS:
                yield f'{mode}/angle/nominal/{angle:+g}', mode, {
                    'initial_angle_deg': angle, 'ac2e2_gain': gains['motion']}
            yield f'ac2e2_force/nominal/{angle:+g}', 'ac2e2', {
                'initial_angle_deg': angle, 'intrinsic_update': 'force', 'ac2e2_gain': gains['force']}
        return
    if stage == 'large-angle':
        for step in (0.00005, 0.000025):
            for mode in METHODS:
                yield f'{mode}/angle/nominal/-20/{step:g}', mode, {
                    'intrinsic_setpoint_m': points['nominal'], 'initial_angle_deg': -20,
                    'intrinsic_sector_deg': 20.5, 'ac2e2_gain': gains['motion'],
                    'physics_step': step}
        return
    if stage == 'tracking':
        for step in (0.00005, 0.000025):
            for mode in METHODS:
                yield f'{mode}/tracking/15deg_100mm/{step:g}', mode, {
                    'intrinsic_setpoint_m': points['g_positive'], 'initial_angle_deg': 15,
                    'intrinsic_initial_position_error_m': 0.1, 'intrinsic_sector_deg': 30,
                    'duration_s': 16.0, 'ac2e2_gain': gains['motion'], 'physics_step': step}
        return
    for mode in (*METHODS, 'fic2'):
        if mode in METHODS:
            for name, x in points.items():
                for angle in ((-0.25, 0.25, -0.125, 0.125) if name in ('nominal', 'g_zero', 'lf_zero')
                              else (-0.25, 0.25)):
                    yield f'{mode}/angle/{name}/{angle:+g}', mode, {
                        'intrinsic_setpoint_m': x, 'initial_angle_deg': angle,
                        'ac2e2_gain': gains['motion']}
        for name in ('nominal', 'lf_zero'):
            for kick in (-0.008, 0.008):
                for step in (0.00005, 0.000025):
                    yield f'{mode}/locking/{name}/{kick:+g}/{step:g}', mode, {
                        'intrinsic_setpoint_m': points[name], 'intrinsic_kick_m': kick,
                        'ac2e2_gain': gains['motion'], 'physics_step': step}
    for name in ('nominal', 'g_zero', 'lf_zero'):
        for angle in (-0.25, 0.25):
            yield f'ac2e2_force/{name}/{angle:+g}', 'ac2e2', {
                'intrinsic_setpoint_m': points[name], 'initial_angle_deg': angle,
                'intrinsic_update': 'force', 'ac2e2_gain': gains['force']}
    for angle in (-0.25, 0.25):
        yield f'ac2e2_weighted/g_negative/{angle:+g}', 'ac2e2', {
            'intrinsic_setpoint_m': points['g_negative'], 'initial_angle_deg': angle,
            'intrinsic_update': 'weighted', 'ac2e2_gain': gains['motion']}
    for mode in METHODS:
        for name in ('g_zero', 'lf_zero'):
            measurements = ((0, 0.0, 0), (1, 0.0, 0), (2, 0.05, 0),
                            (2, 0.0, 5), (2, 0.05, 5))
            for step, settings in ((0.00005, measurements), (0.000025, ((2, 0.0, 0), (2, 0.05, 5)))):
                for force_gain, noise, delay in settings:
                    yield f'{mode}/measurement/{name}/{step:g}/{force_gain}/{noise:g}_{delay}', mode, {
                        'intrinsic_setpoint_m': points[name], 'initial_angle_deg': 0.25,
                        'physics_step': step, 'force_gain': force_gain, 'force_noise_std_N': noise,
                        'force_delay_samples': delay, 'force_noise_seed': 1729,
                        'ac2e2_gain': gains['motion']}


def run(root, entry):
    slot, (name, mode, options) = entry
    output = root / name
    control = output / f'{mode}_controller.csv'
    contact = output / f'{mode}_contact.csv'
    marker = output / f'{mode}_complete.txt'
    if (marker.exists() and last_sample_time(contact) >= last_sample_time(control) and
            initial_pose_error(output, mode) <= INITIAL_JOINT_TOLERANCE_RAD):
        return
    command = [sys.executable, str(RUNNER), f'--{mode}', '--output', str(output),
               '--ros-domain-id', str(100+slot),
               *[f'--{key.replace("_", "-")}={value}' for key, value in options.items()]]
    # Preserve logs when a transport startup retry or a previous interrupted run leaves partial output.
    for attempt in range(2):
        if output.exists():
            counter = 1
            while (archive := output.with_name(f'{output.name}.attempt-{counter}')).exists():
                counter += 1
            output.rename(archive)
        try:
            subprocess.run(command, check=True)
            return
        except subprocess.CalledProcessError:
            log = output / f'{mode}_launch.log'
            transient = log.exists() and 'Stale Franka model/state snapshot' in log.read_text() and (
                not control.exists() or len(control.read_bytes().splitlines()) == 1)
            invalid_result = marker.exists() and (last_sample_time(contact) < last_sample_time(control) or
                initial_pose_error(output, mode) > INITIAL_JOINT_TOLERANCE_RAD)
            if attempt or not (transient or invalid_result):
                raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('scan', 'probes', 'calibration', 'paired', 'large-angle', 'tracking'))
    parser.add_argument('--root', type=Path, default=Path('results/ac2e2_iac2e2'))
    parser.add_argument('--jobs', type=int, default=3, choices=range(1, 9))
    parser.add_argument('--domain-base', type=int, default=100, choices=range(100, 173),
                        metavar='100..172', help='Offset domains when running two batches')
    parser.add_argument('--prefix', default='', help='Run case paths beginning with this string')
    args = parser.parse_args()
    matrix = [case for case in cases(args.stage) if case[0].startswith(args.prefix)]
    assert matrix and len({case[0] for case in matrix}) == len(matrix), 'Empty or duplicate cases'
    lanes = [matrix[index::args.jobs] for index in range(args.jobs)]

    def run_lane(lane):
        slot, entries = lane
        for entry in entries:
            run(args.root, (slot+args.domain_base-100, entry))

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(run_lane, enumerate(lanes)))


if __name__ == '__main__':
    main()
