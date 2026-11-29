#!/usr/bin/env python3
"""Validate and plot the HFS IAC1E2 run from its ROS bag and contact log."""
import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from gazebo_fr3_hfs_cartesian_force_report import JOINTS, PHASES, chart, plt, read_bag

CONTROLLER = 'cartesian_hybrid_iac1_controller'
PLUGIN = 'fr3_contact_controller/CartesianHybridIac1Controller'


def rms(values):
    return float(np.sqrt(np.mean(values**2)))


def analyze(run, figures):
    controllers = (run / 'list_controllers.txt').read_text().splitlines()
    assert any(line.split() == [CONTROLLER, PLUGIN, 'active'] for line in controllers)
    interfaces = (run / 'list_hardware_interfaces.txt').read_text()
    assert all(f'{joint}/effort [available] [claimed]' in interfaces for joint in JOINTS)
    robot = ET.parse(run / 'fr3_hfs.urdf')
    assert robot.findtext('ros2_control/hardware/plugin') == 'fr3_hmfc/HfsHardware'
    mu = float(robot.findtext("gazebo/plugin[@name='fr3_hmfc::Fic1Contact']/friction_mu"))
    settings = yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text())
    params = settings[CONTROLLER]['ros__parameters']
    vertical = params.get('vertical_wrist', False)
    compensated = params.get('friction_compensation_mu', 0.0) > 0.0
    estimated_geometry = params.get('friction_compensation_estimated_geometry', False)
    wrist_telemetry = vertical or compensated
    columns = 34 if estimated_geometry else (33 if compensated else (30 if vertical else 29))
    tracking, joints = read_bag(run / 'bag', f'/{CONTROLLER}/force_tracking', (columns,))
    stamp, elapsed, target, f_ref, measured, compression, x, z, phase = tracking[:, :9].T
    command = tracking[:, 9:16]
    vz, _, xd, vxd, vx, fx, zd, vzd, fz, angle, estimate, rate, nominal = tracking[:, 16:29].T

    phases = phase[np.r_[True, phase[1:] != phase[:-1]]].astype(int)
    assert phases.tolist() == [0, 1, 2, 3], f'Unexpected phase sequence {phases.tolist()}'
    terminal = np.flatnonzero(phase == 3)[0]
    assert np.all(command[-1] == 0.0), 'Terminal efforts did not reach zero'
    assert np.all(np.abs(command) <= [12, 12, 12, 12, 5, 5, 5])
    origin = np.median(stamp[:terminal] - elapsed[:terminal])
    t = stamp - origin
    stop = elapsed[terminal]
    active = phase == 2
    first, last = np.flatnonzero(active)[[0, -1]]
    assert abs(stop - elapsed[first] - params['run_duration_s']) < 0.03
    raw_compression = f_ref[active] + params['force_kp'] * (f_ref[active] - measured[active])
    np.testing.assert_allclose(compression[active], np.minimum(raw_compression, 10), atol=1e-12)

    contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
    ct = contact['sim_time_s'] - origin
    assert np.all(np.diff(ct) > 0) and ct[0] < 0 < stop < ct[-1]
    shown_contact = (ct >= 0) & (ct <= stop + 0.3)
    force = contact['force_N']
    confirmed = (ct >= t[first]) & (ct <= t[last])
    steady = confirmed & (ct >= t[first] + 0.5)
    min_confirmed = np.min(contact['force_min_N'][confirmed])
    assert min_confirmed > 0.0, 'Lost physical contact during the move'
    peak = int(np.argmax(np.where((ct >= 0) & (ct <= stop), contact['force_max_N'], 0)))
    assert np.all(contact['stem_clearance_min_m'][shown_contact] > 0.0)
    np.testing.assert_allclose(
        [x[0], z[0]], [np.interp(t[0], ct, contact[k]) for k in ('px_m', 'pz_m')], atol=1e-5)
    if mu == 0.0:
        assert abs(angle[last] - nominal[last]) < abs(angle[first] - nominal[first])
    joint_time = joints[:, 0] - origin
    joint_window = (joint_time >= 0) & (joint_time <= stop + 0.3)
    jt = joint_time[joint_window][::10]
    q, dq, effort = np.split(joints[joint_window, 1:][::10], 3, axis=1)
    world = ET.parse(run / 'fr3_hfs.world.sdf')

    result = {
        'phase_sequence': [*PHASES[:2], 'force_control', 'complete'],
        'physics_step_s': float(world.findtext('world/physics/max_step_size')),
        'controller_rate_hz': settings['controller_manager']['ros__parameters']['update_rate'],
        'first_force_control_s': float(elapsed[first]),
        'terminal_time_s': float(stop),
        'telemetry_samples': len(tracking),
        'joint_state_samples': len(joints),
        'max_bag_clock_offset_s': float(np.max(np.abs(t[:terminal] - elapsed[:terminal]))),
        'reference_travel_mm': float(1e3 * (xd[last] - xd[first])),
        'actual_x_travel_mm': float(1e3 * (x[last] - x[first])),
        'end_x_error_mm': float(1e3 * (x[last] - xd[last])),
        'xz_position_rmse_mm': [1e3 * rms(x[active] - xd[active]),
                                 1e3 * rms(z[active] - zd[active])],
        'xz_velocity_rmse_mm_s': [1e3 * rms(vx[active] - vxd[active]),
                                   1e3 * rms(vz[active] - vzd[active])],
        'initial_estimate_deg': float(np.rad2deg(angle[first])),
        'final_estimate_deg': float(np.rad2deg(angle[last])),
        'force_feedback_mean_N': float(np.mean(measured[active])),
        'force_feedback_rmse_N': rms(measured[active] - f_ref[active]),
        'settled_normal_mean_N': float(np.mean(force[steady])),
        'settled_normal_rmse_N': rms(force[steady] - target[last]),
        'minimum_confirmed_normal_N': float(min_confirmed),
        'peak_normal_N': float(contact['force_max_N'][peak]),
        'peak_normal_time_s': float(ct[peak]),
        'min_stem_clearance_mm': float(1e3 * np.min(contact['stem_clearance_min_m'][shown_contact])),
        'max_active_joint_excursion_rad': np.max(
            np.abs(q[:, [1, 3]] - joints[np.argmin(np.abs(joint_time)), [2, 4]]), axis=0).tolist(),
        'peak_controller_effort_Nm': np.max(np.abs(command), axis=0).tolist(),
        'force_feedback_unsaturated': bool(np.all(raw_compression <= 10)),
        'final_effort_zero': True,
    }
    friction_x = contact['friction_x_N'] if mu > 0.0 else np.zeros_like(force)
    friction_y = contact['friction_y_N'] if mu > 0.0 else np.zeros_like(force)
    tangent = np.hypot(friction_x, friction_y)
    limit = mu * force
    if mu > 0.0:
        sliding = confirmed & (contact['slip_time_s'] > 0)
        max_fraction = np.max(contact['friction_ratio_max'][confirmed])
        assert np.any(sliding), 'No sliding during confirmed contact'
        assert np.isclose(max_fraction, 1.0), 'Unexpected Coulomb limit utilization'
        assert np.all(tangent <= limit * (1 + 1e-6) + 1e-9), 'Exceeded Coulomb limit'
        result.update({
            'friction_mu': mu,
            'slip_time_confirmed_s': float(np.sum(contact['slip_time_s'][sliding])),
            'median_sliding_friction_x_N': float(np.median(contact['friction_x_N'][sliding])),
            'peak_tangent_force_N': float(np.max(tangent[shown_contact])),
            'max_coulomb_limit_fraction': float(max_fraction),
        })
    if compensated:
        assert params['friction_compensation_mu'] == mu
        contact_plugin = robot.find("gazebo/plugin[@name='fr3_hmfc::Fic1Contact']")
        assert params['friction_compensation_radius_m'] == float(contact_plugin.findtext('sphere_radius'))
        assert params['friction_compensation_stiffness'] == float(
            contact_plugin.findtext('tangent_stiffness'))
        analytic_x, analytic_z, compensation_tangent = tracking[:, 30:33].T
        compensation_angle = tracking[:, 33] if estimated_geometry else np.zeros_like(analytic_z)
        normal_projection = np.maximum(
            0.0, -np.sin(compensation_angle) * analytic_x + np.cos(compensation_angle) * analytic_z)
        compensation_x = np.cos(compensation_angle) * compensation_tangent
        np.testing.assert_allclose(measured[active], np.hypot(analytic_x[active], analytic_z[active]),
                                   atol=1e-12)
        assert np.all(np.abs(compensation_tangent[active]) <= mu * normal_projection[active] + 1e-12)
        result['friction_compensation'] = {
            'feedback': 'analytic_xz_magnitude',
            'peak_compensation_force_N': float(np.max(np.abs(compensation_x[active]))),
            'tangential_force_residual_rmse_N': rms((analytic_x + compensation_x)[active]),
        }
        if estimated_geometry:
            result['friction_compensation']['geometry'] = 'previous_effective_angle'
            result['friction_compensation']['peak_compensation_z_N'] = float(
                np.max(np.abs((np.sin(compensation_angle) * compensation_tangent)[active])))
    if wrist_telemetry:
        from gazebo_fr3_hfs_vertical_report import shaft_tilt

        wrist_time = joint_time[joint_window]
        wrist_positions = joints[joint_window, 1:8]
        tilt = shaft_tilt(run / 'fr3_hfs.urdf', wrist_positions)
        wrist_active = (wrist_time >= t[first]) & (wrist_time <= t[last])
        assert np.any(wrist_active)
        posture_window = wrist_active
        if mu > 0.0:
            # Each contact row records whether sliding occurred in its preceding interval.
            contact_rows = np.searchsorted(ct, wrist_time[wrist_active])
            posture_window = wrist_active.copy()
            posture_window[wrist_active] = sliding[contact_rows]
        assert np.any(posture_window)
        q6_reference = tracking[active, 29]
        q6_measured = np.interp(t[active], wrist_time, wrist_positions[:, 5])
        wrist_mode = 'vertical_wrist' if vertical else 'held_wrist'
        direction_key = 'target_shaft_base' if vertical else 'tilt_reference_direction_base'
        result[wrist_mode] = {
            direction_key: [0, 0, -1],
            'max_tracking_tilt_deg': float(np.max(tilt[wrist_active])),
            'max_tilt_deg': float(np.max(tilt[posture_window])),
            'rms_tilt_deg': rms(tilt[posture_window]),
            'tilt_samples': int(np.count_nonzero(posture_window)),
            'tilt_window': 'sliding' if mu > 0.0 else 'tracking',
            'q6_reference_range_deg': np.rad2deg([np.min(q6_reference), np.max(q6_reference)]).tolist(),
            'q6_tracking_rmse_deg': float(np.rad2deg(rms(q6_reference - q6_measured))),
        }
    (run / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    np.savetxt(run / 'iac1e2_tracking.csv', np.column_stack([t, tracking]), delimiter=',',
               fmt='%.12g', comments='', header=','.join([
                   'aligned_time_s', 'bag_time_s', 'controller_time_s', 'target_N', 'reference_N',
                   'measured_N', 'compression_N', 'x_m', 'z_m', 'phase',
                   *[f'command_{i}_Nm' for i in range(1, 8)], 'vz_mps', 'max_vz_mps', 'xd_m',
                   'vxd_mps', 'vx_mps', 'Fx_N', 'zd_m', 'vzd_mps', 'Fz_N',
                   'effective_angle_rad', 'internal_estimate_rad', 'estimate_rate_rad_s',
                   'nominal_angle_rad',
                   *(['q6_reference_rad'] if wrist_telemetry else []),
                   *(['analytic_Fx_N', 'analytic_Fz_N'] if compensated else []),
                   *(['friction_compensation_tangent_N', 'friction_geometry_angle_rad']
                     if estimated_geometry else (['friction_compensation_x_N'] if compensated else [])),
               ]))

    figures.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'pdf.fonttype': 42,
                         'mathtext.fontset': 'stix', 'axes.grid': True, 'grid.alpha': 0.25})
    a = elapsed[active]
    shown = t <= stop + 0.3
    normal_label = 'F_z' if compensated else 'f'
    position_panels = [
        (r'$\Delta p_1\;[\mathrm{mm}]$', [(a, 1e3*(x[active]-xd[first]), '-', r'$\Delta p_1$'),
                                        (a, 1e3*(xd[active]-xd[first]), '--', r'$\Delta p_{d,1}$')]),
        (r'$\Delta p_2\;[\mathrm{\mu m}]$', [(a, 1e6*(z[active]-zd[first]), '-', r'$\Delta p_2$'),
                                          (a, 1e6*(zd[active]-zd[first]), '--', r'$\Delta p_{d,2}$')]),
    ]
    chart(figures, 'tracking', position_panels + [
        (r'$\dot p_1\;[\mathrm{mm/s}]$', [(a, 1e3*vx[active], '-', r'$\dot p_1$'),
                                        (a, 1e3*vxd[active], '--', r'$\dot p_{d,1}$')]),
        (r'$\dot p_2\;[\mathrm{mm/s}]$', [(a, 1e3*vz[active], '-', r'$\dot p_2$'),
                                        (a, 1e3*vzd[active], '--', r'$\dot p_{d,2}$')]),
    ])
    chart(figures, 'force-and-wrench', [
        (r'$f\;[\mathrm{N}]$', [(ct[shown_contact], force[shown_contact], '-', rf'${normal_label}$'),
                                (t[shown], measured[shown], '-.', r'$f_m$'),
                                (t[shown], f_ref[shown], '--', r'$f_d$')]),
        (r'$u_f,\,F\;[\mathrm{N}]$', [(t[shown], compression[shown], '-', r'$u_f$'),
                                      (t[shown], fx[shown], '-.', r'$F_1$'),
                                      (t[shown], fz[shown], '--', r'$F_2$')]),
    ])
    angle_panel = (r'$\theta\;[\mathrm{deg}]$', [
        (a, np.rad2deg(angle[active]), '-', r'$\bar{\theta}$'),
        (a, np.rad2deg(estimate[active]), '-.', r'$\hat{\theta}$'),
        (a, np.rad2deg(nominal[active]), '--', r'$\theta$'),
    ])
    ct_active = ct[confirmed]
    friction_panels = [
        (r'$F_t\;[\mathrm{N}]$', [
            (ct_active, friction_x[confirmed], '-', r'$F_{t,x}$'),
            (ct_active, friction_y[confirmed], '--', r'$F_{t,y}$')]),
        (r'$\|F_t\|\;[\mathrm{N}]$', [
            (ct_active, tangent[confirmed], '-', r'$\|F_t\|$'),
            (ct_active, limit[confirmed], '--', rf'$\mu {normal_label}$')]),
    ]
    chart(figures, 'tracking-summary', position_panels + [
        (r'$e_{p,1}\;[\mathrm{mm}]$', [(a, 1e3*(xd[active]-x[active]), '-', None)]),
        (r'$e_{p,2}\;[\mathrm{\mu m}]$', [(a, 1e6*(zd[active]-z[active]), '-', None)]),
        (rf'${normal_label},\,f_m,\,f_d\;[\mathrm{{N}}]$', [(a, measured[active], '-', r'$f_m$'),
                                           (a, f_ref[active], '--', r'$f_d$'),
                                           (ct_active, force[confirmed], '-.', rf'${normal_label}$')]),
        angle_panel,
    ] + friction_panels, columns=2)
    if mu > 0.0:
        chart(figures, 'friction', friction_panels)
    if compensated:
        chart(figures, 'friction-compensation', [
            (r'$F_x\;[\mathrm{N}]$', [
                (a, -analytic_x[active], '-', r'$-F_{t,x}$'),
                (a, compensation_x[active], '--', r'$-\widehat F_{t,x}$')]),
            (r'$F_{t,x}-\widehat F_{t,x}\;[\mathrm{N}]$', [
                (a, (analytic_x + compensation_x)[active], '-', None)]),
        ])
    if wrist_telemetry:
        tilt_curves = [(wrist_time[wrist_active], tilt[wrist_active], '-', r'$\alpha$')]
        if vertical:
            tilt_curves.append((a, np.zeros_like(a), '--', r'$\alpha_d$'))
        chart(figures, 'vertical-wrist' if vertical else 'held-wrist', [
            (r'$\alpha\;[\mathrm{deg}]$', tilt_curves),
            (r'$q_6\;[\mathrm{deg}]$', [
                (t[active], np.rad2deg(q6_measured), '-', r'$q_6$'),
                (t[active], np.rad2deg(q6_reference), '--', r'$q_{6,d}$')]),
        ])
    chart(figures, 'adaptation', [
        angle_panel,
        (r'$\dot{\hat{\theta}}\;[\mathrm{deg/s}]$', [(a, np.rad2deg(rate[active]), '-', None)]),
    ])
    chart(figures, 'joints', [
        (ylabel, [(jt, values[:, i], '-', rf'${symbol}_{i+1}$') for i in range(7)])
        for ylabel, symbol, values in [(r'$q\;[\mathrm{rad}]$', 'q', q),
                                        (r'$\dot{q}\;[\mathrm{rad/s}]$', r'\dot{q}', dq)]
    ])
    chart(figures, 'effort', [
        (r'$\tau\;[\mathrm{N\,m}]$',
         [(t[shown], command[shown, i], '-', rf'$\tau_{i+1}$') for i in range(7)]),
        (r'$\tau_m\;[\mathrm{N\,m}]$',
         [(jt, effort[:, i], '-', rf'$\tau_{{m,{i+1}}}$') for i in range(7)]),
    ])
    print(json.dumps(result, indent=2))


def check_matching_models(runs):
    for model in ('fr3_hfs.urdf', 'fr3_hfs_bare_model.urdf', 'fr3_hfs.world.sdf'):
        descriptions = [(run / model).read_text().replace(str(run), '<run_dir>') for run in runs]
        assert descriptions[0] == descriptions[1], f'Mismatched model {model}'


def compare_gains(baseline, tuned, figures):
    runs = [baseline.resolve(), tuned.resolve()]
    settings = [yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text()) for run in runs]
    gains = [config[CONTROLLER]['ros__parameters'].pop('adaptation_gamma') for config in settings]
    assert 0 < gains[0] < gains[1] and settings[0] == settings[1], 'Expected only a gain increase'
    check_matching_models(runs)

    threshold_deg = 0.1
    angles, normal_forces, x_errors, z_errors = [], [], [], []
    result = {'threshold_deg': threshold_deg}
    for key, run, gain, style in zip(('baseline', 'tuned'), runs, gains, ('-', '--')):
        rows = np.genfromtxt(run / 'iac1e2_tracking.csv', delimiter=',', names=True)
        active = rows[rows['phase'] == 2]
        t = active['controller_time_s'] - active['controller_time_s'][0]
        angle = np.rad2deg(np.abs(active['effective_angle_rad'] - active['nominal_angle_rad']))
        stays_below = np.flatnonzero(np.maximum.accumulate(angle[::-1])[::-1] <= threshold_deg)
        contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
        ct = contact['sim_time_s'] - active['bag_time_s'][0]
        steady = (ct >= 0.5) & (ct <= t[-1])
        last_second = steady & (ct >= t[-1] - 1.0)
        normal = contact['force_N']
        label = rf'$\gamma={gain:g}$'
        angles.append((t, angle, style, label))
        normal_forces.append((ct[steady], normal[steady], style, label))
        x_errors.append((t, 1e3 * (active['xd_m'] - active['x_m']), style, label))
        z_errors.append((t, 1e6 * (active['zd_m'] - active['z_m']), style, label))

        metrics = json.loads((run / 'validation.json').read_text())
        assert metrics['phase_sequence'][-1] == 'complete' and metrics['final_effort_zero']
        result[key] = {
            'adaptation_gamma': gain,
            'initial_effective_angle_deg': metrics['initial_estimate_deg'],
            'final_effective_angle_deg': metrics['final_estimate_deg'],
            'time_reaches_and_stays_within_threshold_s':
                float(t[stays_below[0]]) if stays_below.size else None,
            'reference_travel_mm': metrics['reference_travel_mm'],
            'actual_x_travel_mm': metrics['actual_x_travel_mm'],
            'xz_position_rmse_mm': metrics['xz_position_rmse_mm'],
            'end_x_error_mm': metrics['end_x_error_mm'],
            'settled_normal_rmse_N': metrics['settled_normal_rmse_N'],
            'settled_normal_mean_N': metrics['settled_normal_mean_N'],
            'last_second_normal_mean_N': float(np.mean(normal[last_second])),
            'minimum_confirmed_normal_N': metrics['minimum_confirmed_normal_N'],
            'peak_normal_N': metrics['peak_normal_N'],
        }

    angles.append(([0, t[-1]], [threshold_deg, threshold_deg], ':', r'$0.1^{\circ}$'))
    normal_forces.append(([0.5, t[-1]], [active['target_N'][-1]] * 2, ':', r'$f_d$'))
    chart(figures, 'gain-comparison', [
        (r'$|\bar{\theta}-\theta|\;[\mathrm{deg}]$', angles),
        (r'$f\;[\mathrm{N}]$', normal_forces),
        (r'$e_{p,1}\;[\mathrm{mm}]$', x_errors),
        (r'$e_{p,2}\;[\mathrm{\mu m}]$', z_errors),
    ])
    (tuned / 'gain_comparison.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))


def compare_force_feedback(baseline, variant, figures):
    runs = [baseline.resolve(), variant.resolve()]
    settings = [yaml.safe_load((run / 'fr3_hfs_controllers.yaml').read_text()) for run in runs]
    parameters = [config[CONTROLLER]['ros__parameters'] for config in settings]
    modes = [params.pop('force_feedback_base_z', False) for params in parameters]
    assert modes == [False, True] and settings[0] == settings[1], 'Expected only a feedback change'
    assert parameters[0]['vertical_wrist'] and parameters[0]['adaptation_gamma'] == 0.4
    check_matching_models(runs)

    normal_curves, feedback_curves, angle_curves = [], [], []
    result = {}
    for key, style, label, run in zip(
            ('magnitude', 'base_z'), ('-', '--'),
            (r'$\mathrm{Magnitude}$', r'$\mathrm{Base\ Z}$'), runs):
        metrics = json.loads((run / 'validation.json').read_text())
        assert metrics['friction_mu'] == 0.4 and metrics['final_effort_zero']
        tracking = np.genfromtxt(run / 'iac1e2_tracking.csv', delimiter=',', names=True)
        active = tracking[tracking['phase'] == 2]
        start = active['bag_time_s'][0]
        t = active['bag_time_s'] - start
        contact = np.genfromtxt(run / 'contact.csv', delimiter=',', names=True)
        ct = contact['sim_time_s'] - start
        confirmed = (ct >= 0.0) & (ct <= t[-1])
        angle = np.rad2deg(active['effective_angle_rad'])
        nominal = np.rad2deg(active['nominal_angle_rad'])
        normal_curves.append((ct[confirmed], contact['force_N'][confirmed], style, label))
        feedback_curves.append((t, active['measured_N'], style, label))
        angle_curves.append((t, angle, style, label))
        result[key] = {name: metrics[name] for name in (
            'settled_normal_mean_N', 'settled_normal_rmse_N', 'force_feedback_mean_N',
            'force_feedback_rmse_N', 'final_estimate_deg', 'actual_x_travel_mm',
        )}
        last_second = confirmed & (ct >= t[-1] - 1.0)
        result[key]['last_second_normal_mean_N'] = float(np.mean(contact['force_N'][last_second]))
        result[key]['effective_angle_error_rmse_deg'] = rms(angle - nominal)

    reference = (t, active['reference_N'], ':', r'$f_d$')
    angle_curves.append((t, nominal, ':', r'$\theta$'))
    chart(figures, 'force-feedback-comparison', [
        (r'$f\;[\mathrm{N}]$', normal_curves + [reference]),
        (r'$f_m\;[\mathrm{N}]$', feedback_curves + [reference]),
        (r'$\bar\theta\;[\mathrm{deg}]$', angle_curves),
    ], legend_columns=3)
    (variant / 'force_feedback_comparison.json').write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--figures', type=Path)
    comparisons = parser.add_mutually_exclusive_group()
    comparisons.add_argument('--baseline', type=Path, help='Processed run at the original gain')
    comparisons.add_argument('--feedback-baseline', type=Path,
                             help='Processed vertical-wrist run using magnitude feedback')
    args = parser.parse_args()
    figures = args.figures or args.run / 'figures'
    analyze(args.run, figures)
    if args.baseline:
        compare_gains(args.baseline, args.run, figures)
    if args.feedback_baseline:
        compare_force_feedback(args.feedback_baseline, args.run, figures)
