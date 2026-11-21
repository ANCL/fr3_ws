#!/usr/bin/env python3
"""Read-only acceptance probe for the single-arm official Gazebo examples."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--duration', type=float, default=20.0)
parser.add_argument('--mode', choices=['impedance', 'hold'], default='impedance')
parser.add_argument('--output', required=True)
args = parser.parse_args()
assert args.duration >= 5, 'Observe at least five wall seconds'
rclpy.init()
node = rclpy.create_node('fr3_baseline_verifier')
buffer = Buffer()
listener = TransformListener(buffer, node)
samples = []
clock = []
errors = []
expected = [f'fr3_joint{i}' for i in range(1, 8)]


def on_joint(msg):
    if set(msg.name) != set(expected):
        errors.append('Joint names differ from the seven bare-arm FR3 joints')
        return
    if any(len(x) != 7 for x in (msg.position, msg.velocity, msg.effort)):
        errors.append('Missing joint position, velocity or effort')
        return
    indices = [msg.name.index(name) for name in expected]
    values = [[float(x[i]) for i in indices] for x in
              (msg.position, msg.velocity, msg.effort)]
    if not all(math.isfinite(v) for group in values for v in group):
        errors.append('Non-finite joint state')
        return
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    samples.append((stamp, *values))


node.create_subscription(JointState, '/joint_states', on_joint, qos_profile_sensor_data)
node.create_subscription(Clock, '/clock', lambda m: clock.append(
    m.clock.sec + m.clock.nanosec * 1e-9), qos_profile_sensor_data)
start = time.monotonic()
while time.monotonic() - start < args.duration:
    rclpy.spin_once(node, timeout_sec=0.05)

report = {'mode': args.mode, 'wall_seconds': time.monotonic() - start,
          'samples': len(samples), 'clock_samples': len(clock), 'errors': list(set(errors))}
try:
    assert not errors, report['errors']
    assert len(samples) >= 100, 'Too few joint-state samples'
    assert len(clock) >= 100, 'Simulation clock unavailable'
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    report.update(min_sample_gap=min(gaps), duplicate_stamps=sum(dt == 0 for dt in gaps), first_stamps=[s[0] for s in samples[:12]])
    assert all(dt >= 0 for dt in gaps), 'Joint timestamps move backwards'
    assert sum(dt > 0 for dt in gaps) >= 100, 'Simulation timestamps do not advance'
    assert max(gaps) < 0.5, 'Joint-state stream has a large simulation-time gap'
    spans = [max(s[1][i] for s in samples) - min(s[1][i] for s in samples)
             for i in range(7)]
    report.update(sim_seconds=samples[-1][0] - samples[0][0],
                  median_sample_period=statistics.median(gaps), max_sample_gap=max(gaps),
                  q_span=spans, final_q=samples[-1][1],
                  max_abs_dq=max(abs(v) for s in samples for v in s[2]),
                  max_abs_effort=max(abs(v) for s in samples for v in s[3]),
                  clock_sim_per_wall=(clock[-1] - clock[0]) / report['wall_seconds'])
    assert report['sim_seconds'] >= 3, 'Insufficient simulation time observed'
    assert max(abs(v) for s in samples for v in s[1]) < 4, 'Joint position diverged'
    assert report['max_abs_dq'] < 5, 'Joint velocity diverged'
    if args.mode == 'hold':
        assert max(spans) < 0.05, 'Gravity-compensated arm drift exceeds 0.05 rad'
    else:
        assert spans[3] > 0.2 and spans[4] > 0.2, 'Expected impedance motion absent'
        assert max(spans) < 1.2, 'Motion exceeds the official trajectory envelope'
        assert max(spans[i] for i in (0, 1, 2, 5, 6)) < 0.2, 'Uncommanded joints drift'
    tf = buffer.lookup_transform('world', 'fr3_link8', rclpy.time.Time())
    report['world_T_flange'] = {'translation': [getattr(tf.transform.translation, k)
                                               for k in ('x', 'y', 'z')],
                                'quaternion_xyzw': [getattr(tf.transform.rotation, k)
                                                   for k in ('x', 'y', 'z', 'w')]}
    assert all(math.isfinite(v) for values in report['world_T_flange'].values() for v in values)
    report['passed'] = True
except Exception as exc:
    report['passed'] = False
    report['failure'] = str(exc)
finally:
    Path(args.output).write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(0 if report['passed'] else 1)
