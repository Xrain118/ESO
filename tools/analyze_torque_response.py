"""Separate external torque from closed-loop motor response in the frozen edge windows.

This is supplementary physics evidence, not a replacement for the frozen T13 gate.
Historical ULogs only support a motor-model estimate; new wrench_audit.csv files
provide actual applied wrench and joint velocity at each Gazebo physics step.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from analyze_x500_t10 import model_calibration
from x500_t13_scenario import AUTHORITY, LOADS, digest

WINDOW = (.015, .090)
FRD_FROM_FLU = np.array([1., -1., -1.])


def physical_load_verified(applied_delta, expected_delta, residual_ratio, balance_error):
    """Require an independently observed load and a consistent dynamic response."""
    return bool(np.allclose(applied_delta, expected_delta, atol=1e-8, rtol=0)
                and .1 < residual_ratio < 2.5 and abs(balance_error) < .15)


def edge_slope(time_us, values, stamp):
    t = (np.asarray(time_us, dtype=float) - stamp) * 1e-6
    slopes = []
    for lo, hi in ((-WINDOW[1], -WINDOW[0]), WINDOW):
        mask = (t >= lo) & (t <= hi)
        if mask.sum() < 3:
            raise ValueError('Insufficient truth samples in frozen edge window')
        slopes.append(np.polyfit(t[mask], np.asarray(values)[mask], 1)[0])
    return slopes[1] - slopes[0]


def integrated_rate(time_us, alpha, sample_us):
    """Zero-order-hold acceleration on each measured physics interval."""
    time_us = np.asarray(time_us, dtype=float)
    if len(time_us) < 2 or np.any(np.diff(time_us) <= 0):
        raise ValueError('Physics timestamps must increase strictly')
    sample_us = np.asarray(sample_us, dtype=float)
    if sample_us.min() < time_us[0] or sample_us.max() > time_us[-1]:
        raise ValueError('Physics evidence does not cover truth samples')
    velocity = np.vstack([np.zeros(3), np.cumsum(
        np.asarray(alpha)[:-1] * np.diff(time_us)[:, None] * 1e-6, axis=0)])
    return np.column_stack([np.interp(sample_us, time_us, velocity[:, i]) for i in range(3)])


def load_motor_estimate(directory, coefficient, arms):
    from pyulog import ULog
    logs = list((directory / 'px4/log').rglob('*.ulg'))
    if len(logs) != 1:
        raise ValueError('Expected one original ULog')
    data = ULog(str(logs[0]), message_name_filter_list=['esc_status']).get_dataset('esc_status').data
    stamps = data['timestamp'].astype(float)
    # GZMixingInterfaceESC stores command rad/s in esc_rpm, not measured RPM.
    command = np.column_stack([data[f'esc[{i}].esc_rpm'] for i in range(4)])
    import xml.etree.ElementTree as ET
    motors = sorted((p for p in ET.parse(directory / 'models/x500/model.sdf').findall('.//plugin')
                     if p.find('motorNumber') is not None), key=lambda p: int(p.findtext('motorNumber')))
    up = np.array([float(p.findtext('timeConstantUp')) for p in motors])
    down = np.array([float(p.findtext('timeConstantDown')) for p in motors])
    time = np.arange(stamps[0], stamps[-1], 4000.)
    target = command[np.maximum(0, np.searchsorted(stamps, time, side='right') - 1)]
    speed = np.zeros_like(target)
    for i in range(1, len(time)):
        tau = np.where(target[i-1] > speed[i-1], up, down)
        speed[i] = target[i-1] + (speed[i-1] - target[i-1]) * np.exp(-.004 / tau)
    return time, (coefficient * speed**2) @ arms, digest(logs[0])


def torque_events(flight, include_fault=False):
    events = []
    previous = np.zeros(3)
    for index, (_, _, torque) in enumerate(LOADS):
        current = np.zeros(3) if torque is None else np.asarray(torque)
        if np.any(current - previous):
            events.append((f'load_{index}', flight['phases_us'][f'load_{index}'], previous, current))
        previous = current
    challenge = AUTHORITY.get(flight['fault'])
    if include_fault and challenge and any(challenge[3]):
        events.append(('fault', flight['phases_us']['fault'], previous, np.asarray(challenge[3])))
    return events


def analyze(directory, include_fault=False, edge_details=False):
    directory = Path(directory)
    flight = json.loads((directory / 'flight.json').read_text())
    truth = np.load(directory / 'truth.npz')
    _, inertia, coefficient, slowdown, arms = model_calibration(directory)
    audit_path = directory / 'wrench_audit.csv'
    actual = audit_path.is_file()
    audit = None
    if actual:
        audit = np.genfromtxt(audit_path, delimiter=',', names=True)
        time = audit['state_us']
        if not np.isfinite(np.column_stack([audit[n] for n in audit.dtype.names])).all():
            raise ValueError('Nonfinite physics evidence')
        if np.any(np.diff(time) != 4000) or np.any(audit['step_end_us'] - time != 4000):
            raise ValueError('Expected continuous 4 ms physics evidence')
        speed = np.column_stack([audit[f'r{i}'] for i in range(4)]) * slowdown
        motor = (coefficient * speed**2) @ arms
        source_hash = digest(audit_path)
    else:
        time, motor, source_hash = load_motor_estimate(directory, coefficient, arms)
    motor_alpha = np.linalg.solve(inertia, motor.T).T
    rows = []
    for event, stamp, previous, current in torque_events(flight, include_fault):
        delta = current - previous
        q = truth['attitude'][np.argmin(abs(truth['attitude_us'].astype(float) - stamp))]
        # Ground truth q maps FRD to NED; torque is expressed in world ENU.
        rotation = Rotation.from_quat(q[[1, 2, 3, 0]])
        body = rotation.inv().apply(delta[[1, 0, 2]] * [1., 1., -1.])
        expected = np.linalg.solve(inertia, body)
        project = lambda value: float(value @ expected / (expected @ expected))
        take = abs(truth['rate_us'].astype(float) - stamp) <= 120000
        sample_us = truth['rate_us'][take].astype(float)
        raw_step = edge_slope(sample_us, truth['rate'][take], stamp)
        motor_step = edge_slope(sample_us, integrated_rate(time, motor_alpha, sample_us), stamp)
        # Reproduce the original diagonal-inertia metric exactly as a separate field.
        # Preserve even the original non-normalizing quaternion arithmetic.
        v = -q[1:]
        ned = delta[[1, 0, 2]] * [1., 1., -1.]
        cross = 2 * np.cross(v, ned)
        legacy_expected = (ned + q[0] * cross + np.cross(v, cross)) / np.array([.02455, .02445, .04520])
        row = dict(event=event, request_px4_us=stamp,
                   frozen_raw_ratio=float(raw_step @ legacy_expected / (legacy_expected @ legacy_expected)),
                   raw_ratio=project(raw_step), motor_ratio=project(motor_step),
                   external_residual_ratio=project(raw_step - motor_step))
        if actual:
            wrench = np.column_stack([audit[f't{axis}'] for axis in 'xyz'])
            force = np.column_stack([audit[f'f{axis}'] for axis in 'xyz'])
            near = abs(time - stamp) <= 100000
            steps = np.flatnonzero(near[1:] & (np.linalg.norm(np.diff(wrench, axis=0), axis=1) > .001)) + 1
            if len(steps) != 1:
                raise ValueError('Expected exactly one actual torque edge near request')
            edge = steps[0]
            applied_delta = wrench[edge] - wrench[edge - 1]
            observed_ratio = float(applied_delta @ delta / (delta @ delta))
            qs = np.column_stack([audit[n] for n in ('qx', 'qy', 'qz', 'qw')])
            body_torque = Rotation.from_quat(qs).inv().apply(wrench) * FRD_FROM_FLU
            external_alpha = np.linalg.solve(inertia, body_torque.T).T
            external_step = edge_slope(sample_us, integrated_rate(time, external_alpha, sample_us), stamp)
            row.update(actual_step_start_us=int(time[edge]),
                       actual_step_end_us=int(audit['step_end_us'][edge]),
                       request_to_step_start_ms=float((time[edge] - stamp) / 1000),
                       actual_torque_delta_enu=applied_delta.tolist(),
                       applied_torque_ratio=observed_ratio,
                       measured_external_ratio=project(external_step),
                       unexplained_ratio=project(raw_step - motor_step - external_step),
                       force_delta_enu=(force[edge] - force[edge - 1]).tolist(),
                       physical_load_verified=physical_load_verified(
                           applied_delta, delta, project(raw_step - motor_step),
                           project(raw_step - motor_step - external_step)))
            if edge_details:
                row.update(expected_torque_before_enu=previous.tolist(),
                           expected_torque_after_enu=current.tolist(),
                           actual_torque_before_enu=wrench[edge-1].tolist(),
                           actual_torque_after_enu=wrench[edge].tolist(),
                           actual_step_delay_us=int(time[edge] - stamp),
                           truth_rate_gap_max_us=int(np.max(np.diff(sample_us))),
                           truth_rate_finite=bool(np.isfinite(truth['rate'][take]).all()),
                           truth_rate_monotonic=bool(np.all(np.diff(sample_us) > 0)))
        rows.append(row)
    return dict(seed=flight['seed'], mode=flight['mode'], window_s=list(WINDOW),
                evidence='measured_physics' if actual else 'command_motor_model_estimate_only',
                source_sha256=source_hash, inertia_frd=inertia.tolist(), edges=rows,
                changes_frozen_acceptance=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--require-physics', action='store_true',
                        help='fail unless actual wrench and dynamic residual both verify (supplementary gate)')
    args = parser.parse_args()
    result = analyze(args.directory)
    text = json.dumps(result, indent=2) + '\n'
    if args.output:
        args.output.write_text(text)
    print(text, end='')
    if args.require_physics and (result['evidence'] != 'measured_physics'
                                or not all(r['physical_load_verified'] for r in result['edges'])):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
