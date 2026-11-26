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
    parser.add_argument('--friction-mu', type=float, default=0)
    parser.add_argument('--tangent-disturbance', type=float, default=0, metavar='N')
    parser.add_argument('--ros-domain-id', type=int, choices=range(100, 180), metavar='100..179',
                        help='Assign distinct domains when running experiments concurrently')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--seven-axis', action='store_true')
    parser.add_argument('--spherical-tool', action='store_true')
    controller = parser.add_mutually_exclusive_group()
    controller.add_argument('--iac1', action='store_true', help='Run IAC1 with the spherical tool')
    controller.add_argument('--iac1e2-020-regulation', action='store_true',
                            help='Run the vertical, fixed-reference 020 force experiment')
    controller.add_argument('--iac1e2', action='store_true', help='Run IAC1E2 with the spherical tool')
    controller.add_argument('--ac1e2', action='store_true', help='Run AC1E2 with the spherical tool')
    controller.add_argument('--fic1-force-feedback', action='store_true', help='Run FIC1 with direct force feedback and the spherical tool')
    controller.add_argument('--fic2a3', action='store_true', help='Run FIC2A3 with the spherical tool')
    parser.add_argument('--no-contact', action='store_true')
    parser.add_argument('--initial-angle-deg', type=float)
    parser.add_argument('--ac1e2-gain', type=float)
    parser.add_argument('--stationary-reference', action='store_true', help='Use the initial TCP position as a fixed reference for local calibration')
    args = parser.parse_args()
    if any(not math.isfinite(v) or v < 0 for v in (args.friction_mu, args.tangent_disturbance)):
        parser.error('Friction coefficient and disturbance must be finite and nonnegative')
    if (args.friction_mu or args.tangent_disturbance) and not args.iac1e2_020_regulation:
        parser.error('Friction and disturbance require --iac1e2-020-regulation')
    prefix = 'regulation' if args.iac1e2_020_regulation else 'fic2a3' if args.fic2a3 else 'ac1e2' if args.ac1e2 else 'iac1e2' if args.iac1e2 else 'iac1' if args.iac1 else 'fic1'
    if prefix != 'fic1' or args.fic1_force_feedback:
        args.spherical_tool = True
    if (args.initial_angle_deg is not None or args.stationary_reference) and not (args.ac1e2 or args.iac1e2):
        parser.error('Initial angle and stationary reference require AC1E2 or IAC1E2')
    if args.ac1e2_gain is not None and not args.ac1e2:
        parser.error('--ac1e2-gain requires --ac1e2')
    if args.ac1e2_gain is not None and (not math.isfinite(args.ac1e2_gain) or args.ac1e2_gain <= 0):
        parser.error('--ac1e2-gain must be finite and positive')
    if args.spherical_tool:
        args.seven_axis = True
        if args.no_contact:
            parser.error('The spherical tool entry runs the contact experiment')
    if args.physics_step is None:
        args.physics_step = 0.00005 if args.spherical_tool else 0.0001
    initial_angle = args.initial_angle_deg if args.initial_angle_deg is not None else (0 if args.ac1e2 else -20)
    case = 'fic1_fr3_0deg_force_feedback' if args.fic1_force_feedback else f'{prefix}_fr3_{abs(initial_angle):g}deg'
    default = ('results/iac1_tracking_020/regulation' if args.iac1e2_020_regulation
               else f'results/{case}/gazebo')
    output = (args.output or Path(default)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    csv_name = 'regulation.csv' if args.iac1e2_020_regulation else f'{prefix}_controller.csv'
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
        launch = (f'{prefix}_sphere.launch.py' if args.spherical_tool else
                  'fic1_seven.launch.py' if args.seven_axis else 'fic1.launch.py')
        extra = [f'contact:={str(not args.no_contact).lower()}'] if args.seven_axis else []
        if args.ac1e2 or args.iac1e2:
            extra += [f'initial_angle_deg:={initial_angle}', f'stationary_reference:={str(args.stationary_reference).lower()}']
        if args.ac1e2_gain is not None:
            extra.append(f'ac1e2_gain:={args.ac1e2_gain}')
        if args.fic1_force_feedback:
            extra.append('force_gain:=1')
        if args.iac1e2_020_regulation:
            launch = 'iac1_tracking_020.launch.py'
            extra = ['regulation:=true', f'friction_mu:={args.friction_mu}',
                     f'tangent_disturbance:={args.tangent_disturbance}']
        process = subprocess.Popen(['ros2', 'launch', 'fr3_hmfc', launch,
            f'output_dir:={output}', f'physics_step:={args.physics_step}',
            f'gui:={str(args.gui).lower()}', *extra], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            deadline = time.monotonic() + (1800 if args.seven_axis else 240)
            while not (output / f'{prefix}_complete.txt').exists():
                if process.poll() is not None:
                    raise RuntimeError(f'Launch exited: inspect {log_path}')
                if '[ERROR]' in log_path.read_text():
                    raise RuntimeError(f'Launch reported an error: inspect {log_path}')
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{prefix.upper()} did not finish: inspect {log_path}')
                time.sleep(0.5)
            duration = 12 if args.iac1e2_020_regulation else 36
            print(f'Completed {duration} s Gazebo run: {output}')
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
