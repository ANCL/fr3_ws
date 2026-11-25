#!/usr/bin/env python3
"""Run one isolated 36 s Gazebo contact experiment and stop its processes."""
import argparse
import json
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
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--seven-axis', action='store_true')
    parser.add_argument('--spherical-tool', action='store_true')
    controller = parser.add_mutually_exclusive_group()
    controller.add_argument('--iac1', action='store_true', help='Run IAC1 with the spherical tool')
    controller.add_argument('--iac1e2', action='store_true', help='Run IAC1E2 with the spherical tool')
    controller.add_argument('--fic2a3', action='store_true', help='Run FIC2A3 with the spherical tool')
    parser.add_argument('--no-contact', action='store_true')
    args = parser.parse_args()
    prefix = 'fic2a3' if args.fic2a3 else 'iac1e2' if args.iac1e2 else 'iac1' if args.iac1 else 'fic1'
    if prefix != 'fic1':
        args.spherical_tool = True
    if args.spherical_tool:
        args.seven_axis = True
        if args.no_contact:
            parser.error('The spherical tool entry runs the contact experiment')
    if args.physics_step is None:
        args.physics_step = 0.00005 if args.spherical_tool else 0.0001
    output = (args.output or Path(f'results/{prefix}_fr3_20deg/gazebo')).resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / f'{prefix}_controller.csv').exists():
        parser.error('Output already contains a run; select a new --output directory')
    env = {**os.environ, 'ROS_DOMAIN_ID': str(100 + os.getpid() % 80), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
           'GZ_PARTITION': f'fr3_{prefix}_{os.getpid()}', 'ROS_LOG_DIR': str(output / 'ros_logs')}
    (output / f'{prefix}_environment.json').write_text(json.dumps({key: env[key] for key in
        ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')}, indent=2) + '\n')
    children = []
    log_path = output / f'{prefix}_launch.log'
    with log_path.open('w') as log:
        launch = (f'{prefix}_sphere.launch.py' if args.spherical_tool else
                  'fic1_seven.launch.py' if args.seven_axis else 'fic1.launch.py')
        extra = [f'contact:={str(not args.no_contact).lower()}'] if args.seven_axis else []
        process = subprocess.Popen(['ros2', 'launch', 'fr3_hmfc', launch,
            f'output_dir:={output}', f'physics_step:={args.physics_step}',
            f'gui:={str(args.gui).lower()}', *extra], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            deadline = time.monotonic() + (600 if args.seven_axis else 240)
            while not (output / f'{prefix}_complete.txt').exists():
                if process.poll() is not None:
                    raise RuntimeError(f'Launch exited: inspect {log_path}')
                if '[ERROR]' in log_path.read_text():
                    raise RuntimeError(f'Launch reported an error: inspect {log_path}')
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{prefix.upper()} did not finish: inspect {log_path}')
                time.sleep(0.5)
            print(f'Completed 36 s Gazebo run: {output}')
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
