#!/usr/bin/env python3
"""Verify the paired physics steps, no-contact run and immutable ODE provenance."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from fic1_compare import load
from fic1_seven_compare import compare, DEFAULT_ODE


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path('results/fic1_fr3_preload_startup'))
    p.add_argument('--ode',type=Path,default=DEFAULT_ODE)
    args=p.parse_args(); root=args.root
    for name in ('final','half_step_final'):
        result=compare(root/name,args.ode)
        (root/name/'fic1_validation.json').write_text(json.dumps(result,indent=2)+'\n')
        assert result['passed'],name
    a,b=load(root/'final/fic1_controller.csv'),load(root/'half_step_final/fic1_controller.csv')
    error=np.hypot(*[a[col]-np.interp(a['time_s'],b['time_s'],b[col]) for col in ('px_m','pz_m')])
    step={'passed':bool(error.max()<0.0001),'position_all_max_difference_m':float(error.max()),
          'position_after_8s_max_difference_m':float(error[a['time_s']>=8].max())}
    (root/'step_comparison.json').write_text(json.dumps(step,indent=2)+'\n');assert step['passed']
    g,c=load(root/'no_contact/fic1_controller.csv'),load(root/'no_contact/fic1_contact.csv')
    t=g['time_s']; assert t[-1]>=36 and np.all(np.diff(t)>0)
    posture=max(float(np.max(np.abs(g[f'q{i}']-g[f'q{i}'][0]))) for i in (1,3,5,6,7))
    normal=float(np.max(np.abs(g['pz_m'][t>=2]-0.2)))
    free={'samples':int(t.size),'duration_s':float(t[-1]),'posture_max_error_rad':posture,
          'normal_after_2s_error_max_m':normal,'applied_force_max_N':float(c['force_max_N'].max()),
          'estimated_force_final_N':float(g['wrench_z'][-1]),'model_state_max_error':float(g['model_q_error'].max()),
          'command_state_max_error_Nm':float(g['command_state_error_Nm'].max()),
          'limited_samples':int(g['limited'].sum()),'period_max_s':float(np.diff(t).max())}
    free['passed']=bool(posture<0.01 and normal<0.0001 and free['applied_force_max_N']==0 and
        free['limited_samples']==0 and free['model_state_max_error']<1e-9 and free['command_state_max_error_Nm']<1e-9 and free['period_max_s']<=0.0021)
    (root/'no_contact/verification.json').write_text(json.dumps(free,indent=2)+'\n');assert free['passed']
    sources=[args.ode,*Path('src/fr3_hmfc').rglob('*.cpp'),*Path('src/fr3_hmfc').rglob('*.hpp'),
             Path('src/fr3_hmfc/launch/fic1_seven.launch.py'),Path('src/fr3_hmfc/config/fr3_hardware.urdf.xacro'),
             *Path('scripts').glob('fic1_seven_*.py')]
    for name in ('final','half_step_final','no_contact'):
        sources.extend((root/name).glob('*.csv'))
        sources.extend((root/name).glob('*.urdf'))
        sources.extend((root/name).glob('*.yaml'))
        sources.extend((root/name).glob('*.sdf'))
        sources.append(root/name/'fic1_run_config.json')
    provenance={'ode_regenerated':False,'ode_source':str(args.ode.resolve()),
                'sha256':{str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(set(sources))}}
    (root/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    print(json.dumps({'step_comparison':step,'no_contact':free},indent=2))


if __name__=='__main__':main()
