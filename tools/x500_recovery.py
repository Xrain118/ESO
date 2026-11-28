"""Offline ground-truth and native ownership checks on the PX4 time axis."""
from bisect import bisect_right

import numpy as np


def position_expiry_evidence(lock_us, control_us, position_us, rows, fault_us, tolerance_us):
    """Confirm the causal-input timeout at its recorded accepted/rejected boundary."""
    if not (tolerance_us > 0 and 0 < position_us <= fault_us <= control_us <= lock_us
            and control_us - position_us > tolerance_us):
        return False
    sent = [r for r in rows if r.sent]
    rejected = [r for r in rows if r.timestamp_sample == control_us and not r.sent]
    if not sent or len(rejected) != 1:
        return False
    last = sent[-1]
    return bool(
        fault_us <= last.timestamp_sample < control_us
        and last.position_valid and last.position_sample == position_us
        and 0 <= last.timestamp_sample - position_us <= tolerance_us
        and not rejected[0].position_valid
    )


def recovery(truth, active, fault, disarm):
    if not 0 < active <= fault < disarm:
        raise ValueError("Missing or unordered active, fault or disarm event")

    def window(name, columns):
        stamps = truth[name + "_us"].astype(np.int64)
        values = truth[name].astype(float)
        if values.shape != (len(stamps), columns) or not len(stamps):
            raise ValueError(f"Missing {name} samples")
        gaps = np.diff(stamps)
        if (stamps[0] > active or stamps[-1] < disarm or np.any(gaps <= 0)
                or np.any(gaps[(stamps[:-1] < disarm) & (stamps[1:] > active)] > 100000)
                or not np.isfinite(values).all()):
            raise ValueError(f"Incomplete {name} coverage")
        return stamps, values

    def at(stamps, values, t):
        return np.array([np.interp(t, stamps, column) for column in values.T])

    pt, p = window("position", 6)
    qt, q = window("attitude", 4)
    norms = np.linalg.norm(q, axis=1)
    if np.any(abs(norms - 1) > 0.01):
        raise ValueError("Invalid truth quaternion")
    q /= norms[:, None]
    q[1:] *= np.cumprod(np.where(np.sum(q[:-1] * q[1:], axis=1) < 0, -1, 1))[:, None]
    samples = np.vstack((at(qt, q, fault), q[(qt > fault) & (qt < disarm)], at(qt, q, disarm)))
    samples /= np.linalg.norm(samples, axis=1)[:, None]
    tilt = np.arccos(np.clip(1 - 2 * np.sum(samples[:, 1:3] ** 2, axis=1), -1, 1))
    final = at(pt, p, disarm)
    dz = float(abs(final[2] - at(pt, p, active)[2]))
    speed = float(np.linalg.norm(final[3:]))
    return dict(peak_tilt_deg=float(np.rad2deg(max(tilt))), landing_tilt_rad=float(tilt[-1]),
                landing_height_error_m=dz, landing_speed_m_s=speed,
                remained_upright=bool(max(tilt) <= np.pi / 2),
                upright_landing=bool(dz < .08 and speed < .2 and tilt[-1] < .2))


def native_sample(data, start):
    modes = data["/fmu/out/vehicle_control_mode"]
    times = [m.timestamp for m in modes]
    motors = {m.timestamp_sample: m for m in data["/fmu/out/actuator_motors"]}
    for a in data["/fmu/out/pregme_allocation"]:
        if a.timestamp_sample < start or a.timestamp_sample not in motors:
            continue
        index = bisect_right(times, a.timestamp) - 1
        if index < 0 or a.timestamp - times[index] > 100000:
            continue
        m = modes[index]
        if (m.flag_control_position_enabled and m.flag_control_velocity_enabled and
                m.flag_control_attitude_enabled and m.flag_control_rates_enabled and
                m.flag_control_allocation_enabled and np.isfinite(motors[a.timestamp_sample].control[:4]).all()):
            return int(a.timestamp)
    raise ValueError("Missing native control flags with fresh allocation and matched motors")
