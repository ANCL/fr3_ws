#!/usr/bin/env python3
"""Run one isolated Gazebo contact experiment and stop its processes."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import psutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--physics-step', type=float)
    parser.add_argument('--friction-mu', type=float)
    parser.add_argument('--tangent-disturbance', type=float, metavar='N')
    parser.add_argument('--ros-domain-id', type=int, choices=range(100, 180), metavar='100..179',
                        help='Assign distinct domains when running experiments concurrently')
    parser.add_argument('--gui', action='store_true')
    controller = parser.add_mutually_exclusive_group()
    controller.add_argument('--iac1', action='store_true', help='Run IAC1 with the spherical tool')
    controller.add_argument('--iac1e2-exp020-regulation', action='store_true',
                            help='Run the vertical, fixed-reference exp020 force experiment')
    controller.add_argument('--iac1e2-exp020-tracking', action='store_true',
                            help='Run the shared hardware IAC1E2 controller in exp020')
    controller.add_argument('--iac1e2', action='store_true', help='Run IAC1E2 with the spherical tool')
    controller.add_argument('--ac1e2', action='store_true', help='Run AC1E2 with the spherical tool')
    controller.add_argument('--fic1-force-feedback', action='store_true', help='Run FIC1 with direct force feedback and the spherical tool')
    controller.add_argument('--fic2a3', action='store_true', help='Run FIC2A3 with the spherical tool')
    parser.add_argument('--initial-angle-deg', type=float)
    parser.add_argument('--ac1e2-gain', type=float)
    parser.add_argument('--stationary-reference', action='store_true', help='Use the initial TCP position as a fixed reference for local calibration')
    parser.add_argument('--tracking-config', type=Path)
    parser.add_argument('--tracking-force', type=float)
    parser.add_argument('--tracking-dx', type=float)
    parser.add_argument('--tracking-dz', type=float)
    args = parser.parse_args()
    if any(not math.isfinite(v) or v < 0 for v in (args.friction_mu, args.tangent_disturbance) if v is not None):
        parser.error('Friction coefficient and disturbance must be finite and nonnegative')
    if (args.friction_mu or args.tangent_disturbance) and not args.iac1e2_exp020_regulation:
        parser.error('Friction and disturbance require --iac1e2-exp020-regulation')
    prefix = 'tracking' if args.iac1e2_exp020_tracking else 'regulation' if args.iac1e2_exp020_regulation else 'fic2a3' if args.fic2a3 else 'ac1e2' if args.ac1e2 else 'iac1e2' if args.iac1e2 else 'iac1' if args.iac1 else 'fic1'
    if (args.initial_angle_deg is not None or args.stationary_reference) and not (args.ac1e2 or args.iac1e2):
        parser.error('Initial angle and stationary reference require AC1E2 or IAC1E2')
    if args.ac1e2_gain is not None and not args.ac1e2:
        parser.error('--ac1e2-gain requires --ac1e2')
    if args.ac1e2_gain is not None and (not math.isfinite(args.ac1e2_gain) or args.ac1e2_gain <= 0):
        parser.error('--ac1e2-gain must be finite and positive')
    tracking = {'tracking_config': args.tracking_config, 'force_target_N': args.tracking_force,
                'dx_m': args.tracking_dx, 'dz_m': args.tracking_dz}
    if any(value is not None for value in tracking.values()) and not args.iac1e2_exp020_tracking:
        parser.error('Tracking options require --iac1e2-exp020-tracking')
    from fr3_hmfc.controller_config import load_config

    extra = []
    if args.iac1e2_exp020_tracking:
        launch = 'cartesian-iac1e2-exp020-tracking'
        default = 'results/iac1_tracking_exp020/tracking'
        extra.extend(f'{name}:={value}' for name, value in tracking.items() if value is not None)
    elif args.iac1e2_exp020_regulation:
        launch = 'cartesian-iac1e2-exp020-regulation'
        default = load_config(launch)['launch']['output_dir']
        for name in ('friction_mu', 'tangent_disturbance'):
            if getattr(args, name) is not None:
                extra.append(f'{name}:={getattr(args, name)}')
    else:
        launch = f'cartesian-{prefix}-sphere'
        if args.fic1_force_feedback:
            launch = 'cartesian-fic1-sphere-force-feedback'

        profile = load_config(launch)
        if args.initial_angle_deg is not None:
            extra.append(f'initial_angle_deg:={args.initial_angle_deg}')
        if args.stationary_reference:
            extra.append('stationary_reference:=true')
        if args.ac1e2_gain is not None:
            extra.append(f'ac1e2_gain:={args.ac1e2_gain}')
        default = profile['launch']['output_dir']
        if not default:
            base = load_config('cartesian-fic1-contact')['controller']
            angle = (args.initial_angle_deg if args.initial_angle_deg is not None else
                     profile['controller'].get('initial_angle_deg', base['initial_angle_deg']))
            default = f'results/{prefix}_fr3_{abs(angle):g}deg/gazebo'

    if args.physics_step is not None:
        extra.append(f'physics_step:={args.physics_step}')
    output = (args.output or Path(default)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    exp020 = args.iac1e2_exp020_tracking or args.iac1e2_exp020_regulation
    csv_name = f'{prefix}.csv' if exp020 else f'{prefix}_controller.csv'
    if (output / csv_name).exists():
        parser.error('Output already contains a run; select a new --output directory')
    domain = args.ros_domain_id if args.ros_domain_id is not None else 100 + os.getpid() % 80
    env = {**os.environ, 'ROS_DOMAIN_ID': str(domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
           'GZ_PARTITION': f'fr3_{prefix}_{os.getpid()}', 'ROS_LOG_DIR': str(output / 'ros_logs')}
    (output / f'{prefix}_environment.json').write_text(json.dumps({key: env[key] for key in
        ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')}, indent=2) + '\n')
    children = []
    log_path = output / f'{prefix}_launch.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'fr3_hmfc', f'{launch}.launch.py',
            f'output_dir:={output}',
            f'gui:={str(args.gui).lower()}', *extra], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            deadline = time.monotonic() + 1800
            while not (output / f'{prefix}_complete.txt').exists():
                failure = output / f'{prefix}_failed.txt'
                if failure.exists():
                    raise RuntimeError(f'{prefix.upper()} stopped: {failure.read_text().strip()}')
                if process.poll() is not None:
                    raise RuntimeError(f'Launch exited: inspect {log_path}')
                if '[ERROR]' in log_path.read_text():
                    raise RuntimeError(f'Launch reported an error: inspect {log_path}')
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{prefix.upper()} did not finish: inspect {log_path}')
                time.sleep(0.5)
            print(f'Completed Gazebo run: {output}')
        finally:
            if process.poll() is None:
                children = psutil.Process(process.pid).children(recursive=True)
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)
            for child in children:
                if child.is_running():
                    child.terminate()
            _, alive = psutil.wait_procs(children, timeout=5)
            for child in alive:
                child.kill()


if __name__ == '__main__':
    main()
