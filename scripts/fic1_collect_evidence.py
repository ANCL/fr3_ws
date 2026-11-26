#!/usr/bin/env python3
"""Check final FIC1 artifacts and record source/data hashes and step sensitivity."""
import gzip
import hashlib
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

from fic1_compare import compare, load


def git(path, *args):
    return subprocess.check_output(['git', '-C', str(path), *args], text=True).strip()


def main():
    workspace = Path(__file__).resolve().parents[1]
    root = workspace / 'results/fic1_fr3_20deg'
    hmfc = workspace.parent / 'hmfc'
    reports = {}
    for run in ('gazebo', 'gazebo_half_step'):
        report = compare(root / 'reference', root / run)
        assert report['passed'] and report['zero_effort_steps_during_run'] == 0
        (root / run / 'fic1_validation.json').write_text(json.dumps(report, indent=2) + '\n')
        reports[run] = report
        robot = ET.parse(root / run / 'fic1_robot.urdf')
        moving = [j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed']
        assert moving == ['fr3_joint2', 'fr3_joint4']
        assert not robot.findall('.//collision') and not robot.findall('.//dynamics')
    g = load(root / 'gazebo/fic1_controller.csv')
    h = load(root / 'gazebo_half_step/fic1_controller.csv')
    d = {name: g[name] - np.interp(g['time_s'], h['time_s'], h[name])
         for name in ('px_m', 'pz_m', 'vx_mps', 'vz_mps')}
    steps = {'position_max_difference_m': float(np.max(np.hypot(d['px_m'], d['pz_m']))),
             'velocity_max_difference_mps': float(np.max(np.hypot(d['vx_mps'], d['vz_mps'])))}
    assert steps['position_max_difference_m'] < 1e-5
    (root / 'fic1_step_comparison.json').write_text(json.dumps(steps, indent=2) + '\n')
    assert '181 MATLAB/libfranka checks passed' in (root / 'reference/fic1_model_check.txt').read_text()
    fixture = json.loads((root / 'reference/fic1_parameters.json').read_text())
    archived_config = json.loads((root / 'gazebo/fic1_run_config.json').read_text())
    assert {key: archived_config[key] for key in fixture} == fixture

    figures = workspace / 'docs/figures/fic1_fr3_20deg'
    assert len(list(figures.glob('*.pdf'))) == 9
    assert len(list(figures.glob('*.png'))) == 10
    with Image.open(figures / 'fic1_motion.gif') as gif:
        assert gif.n_frames == 361 and gif.size == (520, 420)
        for i in range(gif.n_frames):
            gif.seek(i)
            gif.load()
    for path in figures.glob('*.png'):
        with Image.open(path) as picture:
            picture.verify()
    for path in (root / 'diagnostics').rglob('*.csv.gz'):
        with gzip.open(path, 'rb') as stream:
            while stream.read(1024 * 1024):
                pass

    manifest_path = root / 'fic1_provenance.json'
    docs = [workspace / name for name in ('README.md', 'docs/zh-cn/README.md',
             'docs/reports/fic1-fr3-20deg.md', 'docs/reports/zh-cn/fic1-fr3-20deg.md')]
    links = 0
    for doc in docs:
        content = doc.read_text()
        assert not re.search(r'@[A-Z_]+@', content), f'Unfilled field in {doc}'
        for target in re.findall(r'!?\[[^\]]*\]\(([^)]+)\)', content):
            if '://' in target or target.startswith('#'):
                continue
            path = (doc.parent / target.split('#')[0]).resolve()
            assert path.exists() or path == manifest_path, f'Broken link: {doc}: {target}'
            links += 1

    sources = [workspace / 'scripts' / name for name in
               ('fic1_export_reference.m', 'fic1_run.py', 'fic1_compare.py', 'fic1_plot.py',
                'fic1_collect_evidence.py')]
    sources += [p for p in (workspace / 'src/fr3_hmfc').rglob('*')
                if p.is_file() and '__pycache__' not in str(p)]
    sources += [hmfc / 'src' / name for name in ('fic_simulation.m', 'hmfc_parameters.m',
        'hmfc_fr3_parameters.m', 'hmfc_fr3_chain.m', 'hmfc_robot_model.m',
        'hmfc_cartesian_controller.m', 'hmfc_force_command.m', 'hmfc_cartesian_reference.m',
        'hmfc_quintic_move.m', 'hmfc_rigid_contact.m')]
    sources.append(hmfc / 'models/fr3_planar_source.json')
    data = [p for p in root.rglob('*') if p.is_file() and p.suffix in ('.csv', '.gz', '.urdf')]
    manifest = {
        'scenario': 'FIC1 / fr3_20deg', 'date_local': '2026-11-21',
        'timezone': 'America/Edmonton', 'workspace_base_commit': git(workspace, 'rev-parse', 'HEAD'),
        'hmfc_commit': git(hmfc, 'rev-parse', 'HEAD'), 'hmfc_worktree_status': git(hmfc, 'status', '--short'),
        'upstream_submodules': git(workspace, 'submodule', 'status'),
        'model_checks': 181, 'validated_local_links': links,
        'reports': reports, 'step_sensitivity': steps,
        'sha256': {str(p.relative_to(workspace) if p.is_relative_to(workspace) else p):
                   hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(sources + data)},
    }
    manifest_path.write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'Passed: two complete runs, 181 model checks, 9 vector plots, 361 GIF frames, '
          f'{links} local links and {len(manifest["sha256"])} source/data hashes.')


if __name__ == '__main__':
    main()
