#!/usr/bin/env python3
"""Plot the Run 04 hardware baseline for the HFS IAC1E2 report."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
from scipy.signal import butter, sosfiltfilt
import xacro
from ament_index_python.packages import get_package_share_directory
from fr3_hmfc.gazebo_scene import _fix_fingers

from gazebo_fr3_hfs_cartesian_force_report import chart, plt
from gazebo_fr3_hfs_cartesian_hybrid_report import rms
from gazebo_fr3_hfs_hybrid_run04_comparison import MOTION, SOURCE, TRAVEL, read_trace


def estimate_contact_force(trace):
    config = Path(get_package_share_directory('fr3_hmfc')) / 'config/gazebo-fr3-hfs'
    document = xacro.process_file(str(config / 'fr3_hfs.urdf.xacro'), mappings={
        'hand': 'true', 'connected_to': 'world', 'include_self_collision_geometry': 'false',
    })
    robot = ET.fromstring(document.toxml())
    _fix_fingers(robot, 0.012)
    model = pin.buildModelFromXML(ET.tostring(robot, encoding='unicode'))
    data = model.createData()
    sphere = model.getFrameId('fr3_hfs_sphere_center')
    radius = float(robot.find("link[@name='fr3_hfs_sphere_center']/collision/geometry/sphere").get('radius'))
    contact_offset = pin.skew(np.array([0.0, 0.0, -radius]))
    assert model.nq == model.nv == 7 and sphere < model.nframes

    jt = trace['joint_t']
    window = (jt >= -0.46) & (jt <= trace['terminal_s'] + 0.1)
    dt = np.median(np.diff(jt[window]))
    time = np.arange(jt[window][0], jt[window][-1], dt)
    states = np.column_stack([np.interp(time, jt, values) for values in trace['joints'].T])
    q, dq, effort = np.split(states, 3, axis=1)
    lowpass = butter(3, 3.0, fs=1 / dt, output='sos')
    ddq = np.gradient(sosfiltfilt(lowpass, dq, axis=0), dt, axis=0)
    jacobians, residuals = [], []
    for position, speed, acceleration, measured in zip(q, dq, ddq, effort):
        jac = pin.computeFrameJacobian(model, data, position, sphere, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        jacobians.append((jac[:3] - contact_offset @ jac[3:]).T)
        residuals.append(pin.rnea(model, data, position, speed, acceleration) - measured)
    residuals = np.array(residuals)
    before_contact = (time > -0.39) & (time < -0.02)
    assert np.count_nonzero(before_contact) >= 3
    bias = np.median(residuals[before_contact], axis=0)
    corrected = sosfiltfilt(lowpass, residuals - bias, axis=0)
    force = np.array([np.linalg.lstsq(jac, residual, rcond=None)[0]
                      for jac, residual in zip(jacobians, corrected)])
    assert np.all(np.isfinite(force))
    return time, force


def analyze(output):
    trace = read_trace(SOURCE)
    time = trace['t']
    moving = (time >= 0) & (time <= MOTION)
    sliding = (time >= 5) & (time <= 35)
    impact = np.flatnonzero((time >= 0) & (time <= 1))
    peak = impact[np.argmax(trace['fz'][impact])]
    tracking = trace['tracking']
    complete = np.flatnonzero(tracking[:, 8] == 3)[0]
    p_1 = tracking[:complete, 6]
    p_d1 = tracking[:complete, 18]
    delta_p_1 = 1000 * (p_1 - (p_d1[-1] - TRAVEL))
    e_p1 = 1000 * (p_d1 - p_1)
    command = tracking[:, 9:16]
    zero = complete + np.flatnonzero(np.all(command[complete:] == 0, axis=1))[0]
    assert np.all(command[zero:] == 0)
    # The controller freezes elapsed time at completion while effort ramps down.
    terminal_time = trace['terminal_s'] + (tracking[complete:zero + 1, 0] - tracking[complete, 0])
    zero_time = terminal_time[-1]

    joint_time = trace['joint_t']
    joint_motion = (joint_time >= 0) & (joint_time <= trace['terminal_s'])
    q, dq, effort = np.split(trace['joints'], 3, axis=1)
    q0 = np.array([np.interp(0, joint_time, values) for values in q.T])
    contact_time, force_estimate = estimate_contact_force(trace)
    tangent_force = np.linalg.norm(force_estimate[:, :2], axis=1)
    contact_sliding = (contact_time >= 5) & (contact_time <= 35)
    metrics = {
        'reference_x_travel_mm': 1000 * TRAVEL,
        'actual_x_travel_at_40_s_mm': float(np.interp(MOTION, time, trace['dx'])),
        'x_error_at_40_s_mm': float(np.interp(MOTION, time, e_p1)),
        'x_position_rmse_mm': rms(e_p1[moving]),
        'x_velocity_rmse_mm_s': rms((trace['vx'] - trace['ref_vx'])[moving]),
        'sliding_force_estimate_mean_N': float(np.mean(trace['fz'][sliding])),
        'sliding_force_estimate_rmse_N': rms((trace['fz'] - trace['ref_fz'])[sliding]),
        'sliding_force_estimate_std_N': float(np.std(trace['fz'][sliding], ddof=1)),
        'first_second_force_estimate_peak_N': float(trace['fz'][peak]),
        'first_second_force_estimate_peak_time_s': float(time[peak]),
        'max_joint_excursion_rad': np.max(np.abs(q[joint_motion] - q0), axis=0).tolist(),
        'complete_time_s': trace['terminal_s'],
        'zero_command_time_s': float(zero_time),
        'sliding_tangential_force_estimate_xy_mean_N': force_estimate[contact_sliding, :2].mean(axis=0).tolist(),
        'sliding_tangential_force_estimate_magnitude_mean_N': float(np.mean(tangent_force[contact_sliding])),
    }

    figures = output / 'figures'
    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    live = time >= 0
    t = time[live]
    tangent_position = (r'$\Delta p_1\;[\mathrm{mm}]$', [
        (t, delta_p_1[live], '-', r'$\Delta p_1$'),
        (t, trace['ref_x'][live], '--', r'$\Delta p_{d,1}$'),
    ])
    normal_position = (r'$\Delta p_2\;[\mathrm{\mu m}]$', [(t, 1000 * trace['dz'][live], '-', None)])
    position_error = (r'$e_{p,1}\;[\mathrm{mm}]$', [(t, e_p1[live], '-', None)])
    normal_error = (r'$e_{p,2}\;[\mathrm{\mu m}]$', [
        (t, -1000 * trace['dz'][live], '-', None),
    ])
    tangent_velocity = (r'$\dot p_1\;[\mathrm{mm/s}]$', [
        (t, trace['vx'][live], '-', r'$\dot p_1$'),
        (t, trace['ref_vx'][live], '--', r'$\dot p_{d,1}$'),
    ])
    normal_velocity = (r'$\dot p_2\;[\mathrm{mm/s}]$', [(t, trace['vz'][live], '-', None)])
    force = (r'$f_m,\,f_d\;[\mathrm{N}]$', [
        (t, trace['fz'][live], '-', r'$f_m$'),
        (t, trace['ref_fz'][live], '--', r'$f_d$'),
    ])
    angle = (r'$\theta\;[\mathrm{deg}]$', [
        (t, np.zeros_like(t), '--', r'$\theta=0^\circ\; (\mathrm{known})$'),
    ])
    wrench = (r'$F_1,\,F_2\;[\mathrm{N}]$', [
        (t, trace['ux'][live], '-', r'$F_1$'),
        (t, trace['uz'][live], '--', r'$F_2$'),
    ])
    contact = (contact_time >= 0) & (contact_time <= trace['terminal_s'])
    ct = contact_time[contact]
    chart(figures, 'tracking-summary', [
        tangent_position, normal_position,
        position_error, normal_error,
        force, angle,
        (r'$\widehat F_t\;[\mathrm{N}]$', [
            (ct, force_estimate[contact, 0], '-', r'$\widehat F_{t,x}$'),
            (ct, force_estimate[contact, 1], '--', r'$\widehat F_{t,y}$'),
        ]),
        (r'$\|\widehat F_t\|\;[\mathrm{N}]$', [
            (ct, tangent_force[contact], '-', r'$\mathrm{Inverse\;dynamics\;estimate}$'),
        ]),
    ], columns=2)
    chart(figures, 'tracking', [tangent_position, normal_position, tangent_velocity, normal_velocity])
    chart(figures, 'force', [force])
    chart(figures, 'task-force', [wrench])

    shown = (joint_time >= 0) & (joint_time <= zero_time + 0.3)
    jt = joint_time[shown]
    chart(figures, 'joints', [
        (ylabel, [(jt, values[shown, i], '-', rf'${symbol}_{i+1}$') for i in range(7)])
        for ylabel, symbol, values in [(r'$q\;[\mathrm{rad}]$', 'q', q),
                                       (r'$\dot{q}\;[\mathrm{rad/s}]$', r'\dot{q}', dq)]
    ])
    first = np.flatnonzero(live)[0]
    command_time = np.r_[t, terminal_time]
    chart(figures, 'effort', [
        (r'$\tau\;[\mathrm{N\,m}]$',
         [(command_time, command[first:zero + 1, i], '-', rf'$\tau_{i+1}$') for i in range(7)]),
        (r'$\tau_m\;[\mathrm{N\,m}]$',
         [(jt, effort[shown, i], '-', None) for i in range(7)]),
    ])
    (output / 'validation.json').write_text(json.dumps(metrics, indent=2) + '\n')
    np.savetxt(output / 'tangential_force_estimate.csv',
               np.column_stack([ct, force_estimate[contact, :2], tangent_force[contact]]),
               delimiter=',', header='time_s,estimated_Ftx_N,estimated_Fty_N,estimated_Ft_magnitude_N', comments='')
    print(json.dumps(metrics, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    analyze(parser.parse_args().output)
