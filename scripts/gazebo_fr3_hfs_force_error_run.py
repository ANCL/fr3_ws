#!/usr/bin/env python3
"""Run and record one isolated HFS force-estimate sensitivity case."""

import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

CASES = {'force': ('cartesian-force-hfs', 'cartesian_force_controller'),
         'iac1': ('cartesian-hybrid-iac1-hfs', 'cartesian_hybrid_iac1_controller')}
JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
TRACKING = ('elapsed_s', 'target_N', 'reference_N', 'feedback_N', 'compression_N',
            'x_m', 'z_m', 'phase', *[f'command_{i}_Nm' for i in range(1, 8)],
            'vz_m_s', 'max_vz_m_s')
IAC1 = ('x_ref_m', 'vx_ref_m_s', 'vx_m_s', 'wrench_x_N', 'z_ref_m',
        'vz_ref_m_s', 'wrench_z_N', 'angle_rad', 'estimate_rad',
        'estimate_rate_rad_s', 'nominal_angle_rad')


def run(args):
    launch, controller = CASES[args.controller]
    output = args.output.resolve()
    profile = args.profile.resolve(strict=True) if args.profile else None
    output.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      GZ_PARTITION='hfs_force_error_' + uuid.uuid4().hex,
                      ROS_HOME=str(output / 'ros'), ROS_LOG_DIR=str(output / 'ros'))
    rclpy.init()
    node = rclpy.create_node('hfs_force_error_recorder')
    node.set_parameters([rclpy.Parameter('use_sim_time', value=True)])
    command = ['ros2', 'launch', 'fr3_hmfc', f'{launch}.launch.py',
               f'gui:={str(args.gui).lower()}', f'output_dir:={output}',
               f'physics_step:={args.physics_step}', 'auto_activate:=false']
    if profile:
        command.append(f'force_error_profile:={profile}')
    (output / 'command.txt').write_text(' '.join(command) + '\n')
    previous_phase, last_joint_time, terminal_samples = None, -1.0, 0
    stationary_since = None
    columns = TRACKING + (IAC1 if args.controller == 'iac1' else ())
    with ((output / 'tracking.csv').open('w', newline='', buffering=1) as tracking,
          (output / 'joint_states.csv').open('w', newline='') as joints,
          (output / 'launch.log').open('w') as log):
        tracking_writer = csv.writer(tracking)
        tracking_writer.writerow(('sim_time_s', *columns))
        joint_writer = csv.writer(joints)
        joint_writer.writerow(('sim_time_s', *[f'{field}_{i}' for field in ('q', 'dq', 'effort')
                                               for i in range(1, 8)]))

        def record_tracking(msg):
            nonlocal previous_phase, terminal_samples
            if terminal_samples >= 12:
                return
            data = msg.data
            if len(data) != len(columns):
                raise ValueError(f'Unexpected {controller} telemetry length: {len(data)}')
            tracking_writer.writerow((node.get_clock().now().nanoseconds * 1e-9, *data))
            phase = int(data[7])
            if phase != previous_phase:
                print(f'phase={phase} elapsed_s={data[0]:.6f} feedback_N={data[3]:.6f}', flush=True)
                previous_phase = phase
            if phase >= 3 and all(value == 0.0 for value in data[8:15]):
                terminal_samples += 1

        def record_joints(msg):
            nonlocal last_joint_time, stationary_since
            if terminal_samples >= 12:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp - last_joint_time < 0.005:
                return
            order = [msg.name.index(joint) for joint in JOINTS]
            if max(abs(msg.velocity[i]) for i in order) <= 0.005:
                if stationary_since is None:
                    stationary_since = stamp
            else:
                stationary_since = None
            joint_writer.writerow((stamp, *[values[i] for values in (msg.position, msg.velocity,
                                                                     msg.effort) for i in order]))
            last_joint_time = stamp

        node.create_subscription(Float64MultiArray, f'/{controller}/force_tracking', record_tracking, 100)
        node.create_subscription(JointState, '/joint_states', record_joints, qos_profile_sensor_data)
        simulation = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        activation = None
        try:
            deadline = time.monotonic() + args.timeout
            while simulation.poll() is None and (
                    time.monotonic() < deadline or (args.gui and terminal_samples >= 12)):
                rclpy.spin_once(node, timeout_sec=0.1)
                if (activation is None and stationary_since is not None and
                        last_joint_time - stationary_since >= 0.5):
                    activation = subprocess.Popen(
                        ['ros2', 'run', 'controller_manager', 'spawner', controller,
                         '--controller-manager-timeout', '20', '--switch-timeout', '10'],
                        stdout=log, stderr=subprocess.STDOUT)
                if activation is not None and activation.poll() not in (None, 0):
                    raise RuntimeError(f'Could not activate {controller}. See {output / "launch.log"}')
                if terminal_samples >= 12 and not args.gui:
                    break
        except KeyboardInterrupt:
            pass
        finally:
            if activation is not None and activation.poll() is None:
                activation.terminate()
                activation.wait()
            if simulation.poll() is None:
                simulation.send_signal(signal.SIGINT)
                try:
                    simulation.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(simulation.pid, signal.SIGKILL)
                    simulation.wait()
            node.destroy_node()
            rclpy.try_shutdown()
    if terminal_samples < 12:
        raise RuntimeError(f'No terminal controller telemetry in {output}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('controller', choices=CASES)
    parser.add_argument('output', type=Path)
    parser.add_argument('--profile', type=Path)
    parser.add_argument('--domain', type=int, default=185)
    parser.add_argument('--timeout', type=float, default=900.0)
    parser.add_argument('--physics-step', type=float, default=0.0002)
    parser.add_argument('--gui', action='store_true')
    run(parser.parse_args())
