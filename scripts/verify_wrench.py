#!/usr/bin/env python3
"""Assert measured force sign, coordinate rotation, and unloaded pose agreement."""
import json
from pathlib import Path
import numpy as np

root = Path(__file__).resolve().parents[1] / 'evidence'
baseline = json.loads((root / 'wrench-baseline.json').read_text())
loaded = json.loads((root / 'wrench-loaded.json').read_text())
hold = json.loads((root / 'gravity-hold.json').read_text())
assert np.linalg.norm(baseline['median_wrench_O'][:3]) < 1
assert abs(loaded['median_wrench_O'][2] + 30) < 5
for data in (baseline, loaded):
    state = data['last']
    x, y, z, w = state['pose'][3:]
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    for i in (0, 3):
        assert np.allclose(rotation.T @ state['wrench_O'][i:i+3],
                           state['wrench_K'][i:i+3], atol=1e-8)
    assert state['O_frame'] == 'fr3_link0' and state['K_frame'] == 'fr3_link8'
assert np.linalg.norm(np.array(baseline['last']['pose'][:3]) -
                      hold['world_T_flange']['translation']) < 1e-5
report = {'passed': True, 'applied_world_force_N': [0, 0, 30],
          'median_estimated_base_force_N': loaded['median_wrench_O'][:3],
          'unloaded_force_norm_N': float(np.linalg.norm(baseline['median_wrench_O'][:3])),
          'sign': 'reaction (opposes applied push)', 'frames_and_rotation_verified': True,
          'unloaded_model_pose_matches_TF': True}
(root / 'wrench-validation.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report, indent=2))
