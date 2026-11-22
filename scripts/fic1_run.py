#!/usr/bin/env python3
"""Run one isolated 36 s FIC1 Gazebo experiment and stop its processes."""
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
    parser.add_argument('--output', type=Path, default=Path('results/fic1_fr3_20deg/gazebo'))
    parser.add_argument('--physics-step', type=float)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--seven-axis', action='store_true')
    parser.add_argument('--spherical-tool', action='store_true')
    parser.add_argument('--no-contact', action='store_true')
    args = parser.parse_args()
    if args.spherical_tool:
        args.seven_axis = True
        if args.no_contact:
            parser.error('The spherical tool entry runs the contact experiment')
    if args.physics_step is None:
        args.physics_step = 0.00005 if args.spherical_tool else 0.0001
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'fic1_controller.csv').exists():
        parser.error('Output already contains a run; select a new --output directory')
    env = {**os.environ, 'ROS_DOMAIN_ID': str(100 + os.getpid() % 80), 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
           'GZ_PARTITION': f'fr3_fic1_{os.getpid()}', 'ROS_LOG_DIR': str(output / 'ros_logs')}
    (output / 'fic1_environment.json').write_text(json.dumps({key: env[key] for key in
        ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'GZ_PARTITION')}, indent=2) + '\n')
    children = []
    with (output / 'fic1_launch.log').open('w') as log:
        launch = 'fic1_sphere.launch.py' if args.spherical_tool else 'fic1_seven.launch.py' if args.seven_axis else 'fic1.launch.py'
        extra = [f'contact:={str(not args.no_contact).lower()}'] if args.seven_axis else []
        process = subprocess.Popen(['ros2', 'launch', 'fr3_hmfc', launch,
            f'output_dir:={output}', f'physics_step:={args.physics_step}',
            f'gui:={str(args.gui).lower()}', *extra], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            deadline = time.monotonic() + (600 if args.seven_axis else 240)
            while not (output / 'fic1_complete.txt').exists():
                if process.poll() is not None:
                    raise RuntimeError(f'Launch exited: inspect {output / "fic1_launch.log"}')
                if '[ERROR]' in (output / 'fic1_launch.log').read_text():
                    raise RuntimeError(f'Launch reported an error: inspect {output / "fic1_launch.log"}')
                if time.monotonic() > deadline:
                    raise TimeoutError(f'FIC1 did not finish: inspect {output / "fic1_launch.log"}')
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
