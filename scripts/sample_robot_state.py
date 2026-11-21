#!/usr/bin/env python3
"""Read-only sampler of the official semantic-component state broadcaster."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path
import rclpy
from franka_msgs.msg import FrankaRobotState
from rclpy.qos import qos_profile_sensor_data

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--duration', type=float, default=5)
parser.add_argument('--output', required=True)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('fr3_state_sampler')
samples = []


def receive(msg):
    q = list(msg.measured_joint_state.position)
    dq = list(msg.measured_joint_state.velocity)
    tau = list(msg.measured_joint_state.effort)
    pose = msg.o_t_ee.pose
    pose_values = [getattr(pose.position, k) for k in ('x', 'y', 'z')] + [
        getattr(pose.orientation, k) for k in ('x', 'y', 'z', 'w')]
    def wrench(value):
        return [getattr(group, k) for group in (value.wrench.force, value.wrench.torque)
                for k in ('x', 'y', 'z')]
    values = q + dq + tau + pose_values + wrench(msg.o_f_ext_hat_k) + wrench(msg.k_f_ext_hat_k)
    assert len(q) == len(dq) == len(tau) == 7
    assert all(math.isfinite(v) for v in values), 'Non-finite Franka state'
    samples.append({'time': msg.time, 'q': q, 'dq': dq, 'tau_J': tau,
                    'pose': pose_values, 'wrench_O': wrench(msg.o_f_ext_hat_k),
                    'wrench_K': wrench(msg.k_f_ext_hat_k),
                    'O_frame': msg.o_f_ext_hat_k.header.frame_id,
                    'K_frame': msg.k_f_ext_hat_k.header.frame_id})


node.create_subscription(FrankaRobotState, '/franka_robot_state_broadcaster/robot_state',
                         receive, qos_profile_sensor_data)
start = time.monotonic()
while time.monotonic() - start < args.duration:
    rclpy.spin_once(node, timeout_sec=0.05)
assert len(samples) >= 100, 'Franka state stream unavailable'
assert samples[-1]['time'] > samples[0]['time'], 'Franka simulation time does not advance'
report = {'samples': len(samples), 'sim_seconds': samples[-1]['time'] - samples[0]['time'],
          'last': samples[-1], 'median_wrench_O': [statistics.median(s['wrench_O'][i]
          for s in samples) for i in range(6)], 'median_wrench_K': [statistics.median(
          s['wrench_K'][i] for s in samples) for i in range(6)], 'passed': True}
Path(args.output).write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
node.destroy_node()
rclpy.shutdown()
