#!/usr/bin/env python3
"""Check arrays printed by the official semantic-component model controller."""
import json
import re
import sys
from pathlib import Path
import numpy as np

text = Path(sys.argv[1]).read_text()
labels = {'mass': 49, 'coriolis': 7, 'gravity': 7, 'joint_pose': 16,
          'joint4_body_jacobian in joint4 frame': 42,
          'end_effector_jacobian in base frame': 42}
report = {}
for label, length in labels.items():
    samples = re.findall(re.escape(label) + r'\s*:\[([^\]]+)\]', text)
    assert samples, f'Missing official model output: {label}'
    values = np.array([[float(v) for v in s.split(',')] for s in samples])
    assert values.shape[1] == length and np.isfinite(values).all(), label
    report[label] = {'samples': len(samples), 'max_abs': float(abs(values).max())}
    if label == 'mass':
        matrices = values.reshape((-1, 7, 7))
        assert np.allclose(matrices, matrices.transpose(0, 2, 1), atol=1e-5)
        eigenvalues = np.linalg.eigvalsh(matrices)
        assert eigenvalues.min() > 0, 'Mass matrix is not positive definite'
        report[label]['minimum_eigenvalue'] = float(eigenvalues.min())
    if label == 'joint_pose':
        for v in values:
            transform = v.reshape((4, 4), order='F')
            assert np.allclose(transform[3], [0, 0, 0, 1], atol=1e-5)
            rotation = transform[:3, :3]
            assert np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            assert abs(np.linalg.det(rotation) - 1) < 1e-5
report['passed'] = True
Path(sys.argv[2]).write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
