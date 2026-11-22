#!/usr/bin/env python3
"""Check offline backend contracts, shared plugin identity and direct library dependencies."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import yaml


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path('results/fic1_fr3_preload_startup'))
    p.add_argument('--run',type=Path,required=True)
    args=p.parse_args(); root=args.root
    real=ET.parse(root/'hardware/fic1_robot.urdf'); sim=ET.parse(args.run/'fic1_robot.urdf')
    required=[]
    for i in range(1,8):
        name=f'fr3_joint{i}'
        for robot in (real,sim):
            assert robot.find(f"joint[@name='{name}']").get('type')=='revolute'
            joint=robot.find(f"ros2_control/joint[@name='{name}']")
            assert joint.find("command_interface[@name='effort']") is not None
            assert {s.get('name') for s in joint.findall('state_interface')}=={'position','velocity','effort'}
        required.extend(f'{name}/{s}' for s in ('position','velocity','effort'))
    required.extend(['fr3/robot_time','fr3/robot_model','fr3/robot_state'])
    assert real.find('ros2_control/hardware/plugin').text=='franka_hardware/FrankaHardwareInterface'
    assert sim.find('ros2_control/hardware/plugin').text=='fr3_hmfc/Fic1SevenHardware'
    sensor=real.find("ros2_control/sensor[@name='fr3_tcp']")
    assert {s.get('name') for s in sensor.findall('state_interface')}=={
        'force.x','force.y','force.z','torque.x','torque.y','torque.z'}
    configs=[yaml.safe_load(path.read_text())
           for path in (root/'hardware/fic1_controllers.yaml',args.run/'fic1_controllers.yaml')]
    types=[config['controller_manager']['ros__parameters']['fic1_controller']['type'] for config in configs]
    initial_force=[config['fic1_controller']['ros__parameters']['initial_normal_force'] for config in configs]
    assert initial_force[0]==initial_force[1]==float(sim.find("ros2_control/hardware/param[@name='initial_normal_force']").text)
    assert types==['fr3_hmfc/Fic1SevenController']*2
    library=Path('install/fr3_hmfc/lib/libfic1_seven_controller.so').resolve()
    needed=subprocess.check_output(['readelf','-d',str(library)],text=True)
    direct=[line.strip() for line in needed.splitlines() if '(NEEDED)' in line]
    assert not any('gz-' in line or 'gazebo' in line.lower() for line in direct)
    report={'passed':True,'connected_to_hardware':False,'active_joints':7,'required_state_interfaces':required,
        'tcp_scalar_interfaces_real_urdf':6,'initial_normal_force_N':initial_force[0],'controller_types':types,'controller_library':str(library),
        'controller_library_sha256':hashlib.sha256(library.read_bytes()).hexdigest(),'direct_dependencies':direct,
        'source_revisions':subprocess.check_output(['git','submodule','status'],text=True).splitlines(),
        'offline_fixture':'model_contract.txt','tool_and_load_source':'RobotState.F_T_EE, EE_T_K, I_total, m_total, F_x_Ctotal',
        'task_calibration':{'frame':'fr3_link0','normal':[0,0,1],'plane_z_m':0.2,'reference_x_m':[0.55,0.75]},
        'real_interface_definition':'src/franka_ros2/franka_hardware/src/franka_hardware_interface.cpp'}
    (root/'offline_contract.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
