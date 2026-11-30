"""Replay all four arms of every seeded block; regenerate evidence, figures and report."""

import argparse
import json
import math
import re
import sqlite3
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import numpy as np
import yaml

from analyze_x500_t12 import IN, OUT, STATUS, matrix_from_rotors, read_bag
from x500_t13_scenario import AUTHORITY, CASES, FAULT_S, LOADS, SCORE, digest, reference

GRID = np.arange(0.0, 26.0, 0.05)
SCORED = (GRID >= SCORE[0]) & (GRID < SCORE[1])


def sample(rows, field, values, t0, grid=GRID):
    stamps = (np.array([getattr(r, field) for r in rows], dtype=float) - t0) * 1e-6
    # Keep the last value at a repeated sample timestamp.
    order = np.argsort(stamps, kind="stable")
    stamps = stamps[order]
    data = np.asarray([values(rows[i]) for i in order], dtype=float)
    return np.stack([np.interp(grid, stamps, data[:, j]) for j in range(data.shape[1])], axis=1)


def vectors(row):
    return [*row.final_torque, row.final_thrust_z]


def residual(row):
    return [*row.unallocated_torque, *row.unallocated_thrust]


def rows_between(rows, t0, start, end, field="timestamp"):
    return [r for r in rows if start <= (getattr(r, field) - t0) * 1e-6 < end]


def yaw(row):
    w, x, y, z = map(float, row.q)
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def verify_reference(data, mode, t0, origin, test):
    ref = data["/pregme_test/reference"] if mode == 3 else data[IN + "trajectory_setpoint"]

    def ref_delta(stamp, p, v, a, y, r):
        pp, vv, aa, yy, rr = reference((stamp - t0) * 1e-6, origin)
        return max(
            abs(
                np.r_[
                    np.subtract(p, pp),
                    np.subtract(v, vv),
                    np.subtract(a, aa),
                    math.remainder(y - yy, 2 * math.pi),
                    r - rr,
                ]
            )
        )

    refs = rows_between(ref, t0, 0.1, 21.0)
    ref_errors = [
        ref_delta(r.timestamp, r.position, r.velocity, r.acceleration, r.yaw, r.yawspeed) for r in refs
    ]
    status = data[STATUS]
    if mode == 3:
        for r in rows_between(status, t0, 0.1, 21.0):
            ref_errors.append(
                ref_delta(
                    r.reference_timestamp,
                    r.reference_position_ned,
                    r.reference_velocity_ned,
                    r.reference_acceleration_ned,
                    r.reference_yaw_ned,
                    r.reference_yawspeed_ned,
                )
            )
    test("reference", len(refs) > 400 and max(ref_errors) < 1e-5)
    return max(ref_errors)


def tracking_error(data, t0, origin, test):
    pos = data[OUT + "vehicle_local_position"]
    att = data[OUT + "vehicle_attitude"]
    dpos = sample(pos, "timestamp_sample", lambda r: [r.x, r.y, r.z], t0)
    desired = [reference(t, origin) for t in GRID]
    err = dpos - np.array([r[0] for r in desired])
    # Interpolate the components of the unit heading vector through +/-pi.
    hc = sample(att, "timestamp_sample", lambda r: [math.cos(yaw(r)), math.sin(yaw(r))], t0)
    ye = np.angle(np.exp(1j * (np.arctan2(hc[:, 1], hc[:, 0]) - np.array([r[3] for r in desired]))))
    e = np.linalg.norm(err, axis=1)
    for n, rows in (("position", pos), ("attitude", att)):
        times = [r.timestamp_sample for r in rows_between(rows, t0, -0.15, 21.2, "timestamp_sample")]
        test(
            n + "_coverage",
            len(times) > 200
            and times[0] <= t0 + 0.05e6
            and times[-1] >= t0 + 21e6
            and max(np.diff(times)) < 150000,
        )
    rms = float(np.sqrt(np.mean(e[SCORED] ** 2)))
    peak = float(max(e[SCORED]))
    test("tracking", rms < 0.25 and peak < 0.5 and max(abs(ye[SCORED])) < 0.35)
    return desired, err, ye, e, rms, peak


def check_allocation(data, mode, t0, cfg, test):
    status = data[STATUS]
    flags = rows_between(data[OUT + "vehicle_control_mode"], t0, *SCORE)
    test(
        "ownership",
        len(flags) > 5
        and all(
            r.flag_control_allocation_enabled
            and r.flag_control_offboard_enabled
            and all(
                bool(v) == (mode != 3)
                for v in (
                    r.flag_control_position_enabled,
                    r.flag_control_velocity_enabled,
                    r.flag_control_attitude_enabled,
                    r.flag_control_rates_enabled,
                )
            )
            for r in flags
        ),
    )
    nominated = rows_between(status, t0, *SCORE)
    test(
        "mode_continuity",
        len(nominated) > 200
        and all(r.active_mode == mode and r.output_enabled == (mode >= 2) for r in nominated),
    )
    alloc = data[OUT + "pregme_allocation"]
    normal = rows_between(alloc, t0, *SCORE)
    axes = np.array([vectors(r) for r in normal])
    delta = axes - np.array([[*r.native_torque, r.native_thrust_z] for r in normal])
    test(
        "normalized_output",
        len(normal) > 100
        and np.isfinite(axes).all()
        and np.all(abs(axes) <= 1.00001)
        and max(axes[:, -1]) <= 1e-5,
    )
    limits = np.array([*cfg["torque_limit"], cfg["thrust_limit"]])
    thrust = data[IN + "vehicle_thrust_setpoint"]
    torque = data[IN + "vehicle_torque_setpoint"]
    if mode == 3:
        pairs = {r.timestamp_sample: r for r in thrust}
        test(
            "paired_commands",
            len(pairs) == len(thrust) == len(torque) > 300
            and sorted(pairs) == [r.timestamp_sample for r in torque],
        )
        vals = np.array(
            [[*q.xyz, -pairs[q.timestamp_sample].xyz[2]] for q in torque if q.timestamp_sample in pairs]
        )
        stamps = np.array([q.timestamp_sample for q in torque if q.timestamp_sample in pairs])
        test(
            "frd_pair",
            all(
                q.timestamp == pairs[q.timestamp_sample].timestamp
                and np.all(pairs[q.timestamp_sample].xyz[:2] == 0.0)
                for q in torque
                if q.timestamp_sample in pairs
            ),
        )
        rates = np.array([*cfg["torque_rate_per_s"], cfg["thrust_rate_per_s"]])
        test(
            "limit_and_slew",
            np.isfinite(vals).all()
            and np.all(abs(vals) <= limits + 1e-6)
            and min(vals[:, 3]) >= 0
            and np.all(
                np.sum(abs(vals[:, :3]), axis=1) <= np.minimum(vals[:, 3], 1 - vals[:, 3]) + 1e-6
            )
            and np.all(abs(np.diff(vals, axis=0)) <= np.diff(stamps)[:, None] * 1e-6 * rates + 1e-6),
        )
        test(
            "envelope",
            all(
                min(r.position_envelope_margin_m) > 0 and min(r.attitude_envelope_margin) > 0
                for r in nominated
            ),
        )
    else:
        test("native_wrench_source", not thrust and not torque)
        if mode == 2:
            all_native = np.array([[*r.native_torque, r.native_thrust_z] for r in alloc])
            all_applied = np.array([vectors(r) for r in alloc])
            all_delta = all_applied - all_native
            times = np.array([r.timestamp_sample for r in alloc], dtype=float)
            # Reliable DELTA comparisons use finite allocation records, including fade-out.
            finite = np.isfinite(all_delta).all(axis=1)
            gaps = np.diff(times)
            transitions = finite[1:] & finite[:-1] & (gaps > 0)
            cap = np.array([0.012, 0.012, 0.010, 0.035])
            slew = np.array([0.024, 0.024, 0.020, 0.070])
            # T11 slews the increment, then gives the incoming native wrench
            # priority at each rail. A moving native rail can remove headroom
            # faster than the nominal correction rate.
            low = np.minimum(0.0, -1.0 - all_native[1:])
            high = np.maximum(0.0, np.array([1.0, 1.0, 1.0, 0.0]) - all_native[1:])
            step = np.maximum(0.0, gaps[:, None]) * 1e-6 * slew
            was_eligible = np.array([r.eligible for r in alloc[1:]])
            previous = np.where(was_eligible[:, None], all_delta[:-1], 0.0)
            reachable_min = np.clip(previous - step, low, high)
            reachable_max = np.clip(previous + step, low, high)
            test(
                "whole_flight_bounded_delta",
                np.all(abs(all_delta[finite]) <= cap + 1e-6)
                and np.all(all_delta[1:][transitions] >= reachable_min[transitions] - 2e-5)
                and np.all(all_delta[1:][transitions] <= reachable_max[transitions] + 2e-5),
            )
            stamps = np.array([r.timestamp_sample for r in normal])
            test(
                "bounded_delta",
                np.all(abs(delta) <= [0.012001, 0.012001, 0.010001, 0.035001])
                and np.all(
                    abs(np.diff(delta, axis=0))
                    <= np.diff(stamps)[:, None] * 1e-6 * np.array([0.024, 0.024, 0.020, 0.070]) + 2e-5
                )
                and all(r.accepting and r.blend == 1 for r in normal),
            )
        else:
            test("read_only", np.max(abs(delta)) < 1e-7 and not data[IN + "pregme_correction"])
    motors = rows_between(data[OUT + "actuator_motors"], t0, *SCORE)
    test(
        "four_motors",
        len(motors) > 100
        and all(
            np.isfinite(r.control[:4]).all()
            and min(r.control[:4]) >= 0
            and max(r.control[:4]) <= 1.0
            and np.isnan(r.control[4:]).all()
            for r in motors
        ),
    )
    return nominated, alloc, axes, delta, limits


def observer_curves(data, nominated, mode, t0, test, cfg=None):
    from analyze_full_trace import read_trace_stream, verify_full_trace_v2

    trace_version, mode3trace = read_trace_stream(data)
    if trace_version == "v2":
        mode3trace = [r for r in mode3trace if r.mode == mode and r.candidate_valid]
    eso = np.full((len(GRID), 6), np.nan)
    sliding = np.full_like(eso, np.nan)
    margin = np.full((len(GRID), 2), np.nan)
    if mode == 3:
        test("full_trace", len(mode3trace) > 300)
        if trace_version == "v2" and cfg is not None:
            verify_full_trace_v2(data["/eso/pregme/full_trace_v2"], cfg, expected_mode=3)
            test(
                "mode3_status_eso_timestamps",
                all(
                    r.position_eso_timestamp_sample > 0 and r.attitude_eso_timestamp_sample > 0
                    for r in nominated
                ),
            )
        eso = sample(
            mode3trace,
            "timestamp_sample",
            lambda r: [*r.position_disturbance_ned_m_s2, *r.attitude_disturbance_frd_rad_s2],
            t0,
        )
        sliding = sample(
            mode3trace,
            "timestamp_sample",
            lambda r: [*r.position_sliding_ned_m_s, *r.attitude_sliding_per_s],
            t0,
        )
        margin = sample(
            nominated,
            "timestamp",
            lambda r: [min(r.position_envelope_margin_m), min(r.attitude_envelope_margin)],
            t0,
        )
    elif mode in (1, 2):
        observed = [r for r in nominated if r.position_eso_status == 1 and r.attitude_eso_status == 1]
        test("shadow_eso", len(observed) > 0.8 * len(nominated))
        if mode == 1 and trace_version == "v2" and cfg is not None:
            verify_full_trace_v2(data["/eso/pregme/full_trace_v2"], cfg, expected_mode=1)
        if observed:
            eso = sample(
                observed,
                "timestamp",
                lambda r: [
                    *r.position_eso_disturbance_hat_ned_m_s2,
                    *r.attitude_eso_disturbance_hat_frd_rad_s2,
                ],
                t0,
            )
    if mode in (1, 2, 3):
        test("finite_eso", np.isfinite(eso[SCORED]).all())
    if mode == 3:
        test(
            "finite_full_trace",
            np.isfinite(sliding[SCORED]).all() and np.isfinite(margin[SCORED]).all(),
        )
    return eso, sliding, margin


def load_response(truth, flight):
    """Project the observed acceleration step onto the known applied wrench.

    Fit velocity on each side of an edge. These short-window estimates include
    closed-loop feedback and can approach zero for a correctly applied load when
    motor feedback cancels the external step. Keep this legacy metric frozen;
    analyze_torque_response.py separates those contributions using physics evidence.
    """

    def slope(key, values, stamp):
        t = (truth[key].astype(float) - stamp) * 1e-6

        def fit(lo, hi):
            mask = (t >= lo) & (t <= hi)
            if np.count_nonzero(mask) < 3:
                raise ValueError(f"Insufficient truth samples near {stamp}")
            return np.polyfit(t[mask], values[mask], 1)[0]

        return fit(0.015, 0.090) - fit(-0.090, -0.015)

    def projection(observed, expected):
        return float(observed @ expected / (expected @ expected))

    ratios = []
    angular = []

    def observe(stamp, force, torque):
        enu_to_ned = lambda xyz: np.array([xyz[1], xyz[0], -xyz[2]])
        if force is not None and any(force):
            expected = enu_to_ned(force) / 2.1043
            accel = slope("position_us", truth["position"][:, 3:], stamp)
            ratios.append(projection(accel, expected))
        if torque is not None and any(torque):
            # Conjugate of the ground-truth FRD-to-NED quaternion.
            i = np.argmin(abs(truth["attitude_us"].astype(float) - stamp))
            w, x, y, z = truth["attitude"][i]
            v = -np.array([x, y, z])
            load = enu_to_ned(torque)
            delta = 2 * np.cross(v, load)
            body = load + w * delta + np.cross(v, delta)
            # Nominal x500 inertia plus the +3% change to the base link.
            expected = body / np.array([0.02455, 0.02445, 0.04520])
            alpha = slope("rate_us", truth["rate"], stamp)
            angular.append(projection(alpha, expected))

    previous_force, previous_torque = np.zeros(3), np.zeros(3)
    for i, (_, force, torque) in enumerate(LOADS):
        force = np.zeros(3) if force is None else np.array(force)
        torque = np.zeros(3) if torque is None else np.array(torque)
        observe(flight["phases_us"][f"load_{i}"], force - previous_force, torque - previous_torque)
        previous_force, previous_torque = force, torque
    if flight["fault"] in AUTHORITY:
        _, _, force, torque = AUTHORITY[flight["fault"]]
        observe(flight["phases_us"]["fault"], force, torque)
    return ratios, angular


def truth_error(directory, flight, desired, veh, land, test):
    t0, origin = flight["t0"], flight["origin"]
    truth = np.load(directory / "truth.npz")
    t_pos = (truth["position_us"].astype(float) - t0) * 1e-6
    t_att = (truth["attitude_us"].astype(float) - t0) * 1e-6

    def interp(values, t, where=GRID):
        return np.column_stack([np.interp(where, t, column) for column in values.T])

    first_truth = interp(truth["position"], t_pos, [0])[0]
    first_q = interp(truth["attitude"], t_att, [0])[0]
    w, x, y, z = first_q
    true_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    heading = true_yaw - origin[3]
    c, s = math.cos(heading), math.sin(heading)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    physical_target = first_truth[:3] + (np.array([r[0] for r in desired]) - origin[:3]) @ rotation.T
    world_e = np.linalg.norm(interp(truth["position"][:, :3], t_pos) - physical_target, axis=1)
    disarm = next(
        (
            r.timestamp
            for r in veh
            if land and r.timestamp >= land.timestamp and r.arming_state != r.ARMING_STATE_ARMED
        ),
        0,
    )
    final_p = interp(truth["position"], t_pos, [(disarm - t0) * 1e-6])[0]
    final_q = interp(truth["attitude"], t_att, [(disarm - t0) * 1e-6])[0]
    landed_tilt = math.acos(float(np.clip(1.0 - 2 * (final_q[1] ** 2 + final_q[2] ** 2), -1, 1)))
    tilt = np.arccos(
        np.clip(1.0 - 2.0 * (truth["attitude"][:, 1] ** 2 + truth["attitude"][:, 2] ** 2), -1, 1)
    )
    fault_s = (flight["phases_us"]["fault"] - t0) * 1e-6
    flight_mask = (t_att >= fault_s) & (t_att <= (disarm - t0) * 1e-6)
    overturn = np.flatnonzero(flight_mask & (tilt > np.pi / 2))
    attitude_outcome = dict(
        peak_fault_tilt_deg=float(np.rad2deg(max(tilt[flight_mask]))),
        first_overturn_s=None if not len(overturn) else float(t_att[overturn[0]] - fault_s),
        land_entry_tilt_deg=(
            None
            if not land
            else float(np.rad2deg(np.interp((land.timestamp - t0) * 1e-6, t_att, tilt)))
        ),
    )
    test("remained_upright", not len(overturn))
    test(
        "upright_landing",
        abs(final_p[2] - first_truth[2]) < 0.08
        and np.linalg.norm(final_p[3:]) < 0.2
        and landed_tilt < 0.2,
    )
    test(
        "physical_initial_state",
        np.linalg.norm(first_truth[3:]) < 0.05 and abs(first_q[1]) + abs(first_q[2]) < 0.01,
    )
    applied_force, applied_torque = load_response(truth, flight)
    test("external_force_response", all(0.2 < ratio < 2.5 for ratio in applied_force))
    test("external_torque_response", all(0.1 < ratio < 2.5 for ratio in applied_torque))
    return (
        first_truth,
        first_q,
        landed_tilt,
        world_e,
        applied_force,
        applied_torque,
        attitude_outcome,
        np.interp(GRID, t_att, np.rad2deg(tilt)),
    )


def check_motor_authority(directory, f, fault_rows, land, latch, test):
    phases = f["phases_us"]
    fault_time = phases["fault"]
    fault_res = np.array([residual(r) for r in fault_rows])
    hardware = json.loads((directory / "ulog_params.json").read_text())
    mix = matrix_from_rotors(hardware["geometry"])
    allocation_error = np.array(
        [mix @ np.r_[r.unallocated_torque, r.unallocated_thrust[2]] for r in fault_rows]
    )
    # Separate the maneuver response from any native landing commands after offboard loss.
    until = min(
        phases["restore"],
        land.timestamp if land else phases["restore"],
        latch.timestamp if latch else phases["restore"],
    )
    induced = [i for i, r in enumerate(fault_rows) if fault_time <= r.timestamp < until]
    actual_axis = np.max(abs(fault_res[induced]), axis=0) if induced else np.zeros(6)
    motor_deficit = np.max(abs(allocation_error[induced]), axis=0) if induced else np.zeros(4)
    if f["fault"] in ("motor_slew", "collective_authority", "yaw_authority"):
        names = {"CA_R0_SLEW"} if f["fault"] == "motor_slew" else set(hardware["initial"])
        changes = hardware["changes"]
        test(
            "motor_limits_applied",
            all(hardware["initial"][n] == 0.0 for n in names)
            and {n for t, n, v in changes if v == AUTHORITY[f["fault"]][1]} == names
            and {n for t, n, v in changes if v == 0.0} == names,
        )
        if f["fault"] == "motor_slew":
            # The first rotor can exhaust the remaining motors' authority later.
            # Verify a directly observed isolated deficit in addition to the ULog
            # proof that only rotor 0 was rate-limited; retain all later peaks.
            isolated = [abs(allocation_error[i]) for i in induced]
            test("single_motor_shortfall", any(d[0] > 0.002 and max(d[1:]) < 0.002 for d in isolated))
        else:
            axis = 5 if f["fault"] == "collective_authority" else 2
            test("requested_axis_shortfall", actual_axis[axis] > 0.002)
    return hardware, actual_axis, motor_deficit


def replay(directory, include_torque_diagnostic=True):
    f = json.loads((directory / "flight.json").read_text())
    manifest = json.loads((directory / "manifest.json").read_text())
    bag = next((directory / "dds").glob("*.db3"))
    data = read_bag(bag)
    mode, t0 = f["mode"], f["t0"]
    origin = f["origin"]
    checks = {}

    def test(name, condition):
        checks[name] = bool(condition)

    raw_profile = yaml.safe_load((directory / "profile.yaml").read_text())["pregme_control"][
        "ros__parameters"
    ]
    cfg = raw_profile["full_control"]
    from profile_hash import compute_profile_hash
    expected_sha, expected_watermark = compute_profile_hash(raw_profile)
    params = dict(line.split() for line in (directory / "px4_params.txt").read_text().splitlines())
    test(
        "x500_allocator",
        [
            float(params[n])
            for n in (
                "SYS_AUTOSTART",
                "CA_AIRFRAME",
                "CA_ROTOR_COUNT",
                "CA_METHOD",
                "CA_PGM_PAIR",
                "COM_OBL_RC_ACT",
                "COM_OF_LOSS_T",
            )
        ]
        == [4001, 0, 4, 2, 1, 4, manifest.get("offboard_loss_s", 0.5)],
    )
    test(
        "fixture_hash",
        manifest["hashes"]["profile"] == digest(directory / "profile.yaml")
        and (raw_profile["fixture"]["parameter_set_sha256"], raw_profile["fixture"]["watermark"])
        == (expected_sha, expected_watermark)
        and bool(data[STATUS])
        and all(
            (s.parameter_set_sha256, s.fixture_watermark) == (expected_sha, expected_watermark)
            for s in data[STATUS]
        ),
    )
    phases = f["phases_us"]
    load_jitter = max(abs((phases[f"load_{i}"] - t0) * 1e-6 - row[0]) for i, row in enumerate(LOADS))
    test(
        "disturbance_alignment",
        load_jitter < 0.05 and abs((phases["fault"] - t0) * 1e-6 - FAULT_S) < 0.05,
    )
    ref_error = verify_reference(data, mode, t0, origin, test)
    status = data[STATUS]
    desired, err, ye, e, rms, peak = tracking_error(data, t0, origin, test)
    nominated, alloc, axes, delta, limits = check_allocation(data, mode, t0, cfg, test)
    thrust = data[IN + "vehicle_thrust_setpoint"]
    torque = data[IN + "vehicle_torque_setpoint"]
    raw = data[OUT + "control_allocator_status"]
    residuals = np.array([residual(r) for r in rows_between(raw, t0, *SCORE)])
    residual_peak = float(np.max(abs(residuals)))
    test("nominal_residual", len(residuals) > 50 and residual_peak < 0.05)
    fault_time = phases["fault"]
    events = data["/eso/pregme/safety_event"]
    fault_rows = rows_between(raw, fault_time, -0.02, 1.36)
    fault_res = np.array([residual(r) for r in fault_rows])
    post = [s for s in status if fault_time - 10000 <= s.timestamp < phases["mission_loss"]]
    latch = next(
        (s for s in post if s.fault_flags & s.FAULT_REENTRY_REQUIRED and not s.output_enabled), None
    )
    veh = data[OUT + "vehicle_status_v1"]
    land = next(
        (r for r in veh if r.timestamp > fault_time and r.nav_state == r.NAVIGATION_STATE_AUTO_LAND),
        None,
    )
    test(
        "land_disarm",
        land
        and any(r.timestamp >= land.timestamp and r.arming_state != r.ARMING_STATE_ARMED for r in veh),
    )
    hb = data[IN + "offboard_control_mode"]
    test(
        "heartbeat_layer",
        len(hb) > 30
        and all(
            r.thrust_and_torque == (mode == 3)
            and r.position == (mode != 3)
            and not any([r.body_rate, r.attitude, r.velocity, r.acceleration, r.direct_actuator])
            for r in hb
        ),
    )
    if mode != 3:
        stable = [r for r in veh if fault_time <= r.timestamp < phases["mission_loss"] - 16000]
        test(
            "native_fault_containment",
            len(stable) > 2
            and all(r.nav_state == r.NAVIGATION_STATE_OFFBOARD for r in stable)
            and land
            and 0 < (land.timestamp - phases["mission_loss"]) * 1e-6 < 1.5,
        )
    if f["fault"] in ("reset_position", "drop_position"):
        original = {r.timestamp_sample: r for r in data[OUT + "vehicle_local_position"]}
        relayed = rows_between(
            data["/pregme_test/position"], fault_time, 0.12, 1.20, "timestamp_sample"
        )
        raw_window = rows_between(list(original.values()), fault_time, 0.12, 1.20, "timestamp_sample")
        if f["fault"] == "drop_position":
            test("position_injection", len(raw_window) > 20 and not relayed)
        else:
            matched = [
                (r, original[r.timestamp_sample]) for r in relayed if r.timestamp_sample in original
            ]
            test(
                "position_injection",
                len(matched) > 20
                and all(r.xy_reset_counter == (o.xy_reset_counter + 1) % 256 for r, o in matched),
            )
    node_log = (directory / "node.log").read_text()
    rejected_stages = re.findall(r"rejected a control sample \(([^)]+)\)", node_log)
    if mode >= 2:
        expected = {"reset_position": 128, "drop_position": 2}.get(f["fault"], 32)
        # Only significant *sustained* residuals are required to trip the allocator gate.
        if f["fault"] in ("reset_position", "drop_position") or latch is not None:
            observer_expired = (
                f["fault"] == "drop_position"
                and mode == 2
                and latch
                and latch.fault_flags & latch.FAULT_CONTROL_COMPUTATION
            )
            envelope_rejected = (
                f["fault"] in AUTHORITY
                and mode == 3
                and latch
                and latch.fault_flags & latch.FAULT_CONTROL_COMPUTATION
                and any("envelope" in stage for stage in rejected_stages)
            )
            # Stage 4 intentionally expires the causal position input before the
            # legacy position watchdog. Require the actual accepted/rejected
            # pairing boundary, not just a generic computation-failure flag.
            from x500_recovery import position_expiry_evidence
            causal_position_expired = (
                f["fault"] == "drop_position" and mode == 3 and latch
                and latch.fault_flags & latch.FAULT_OBSERVER_TIMING
                and latch.fault_flags & latch.FAULT_CONTROL_COMPUTATION
                and position_expiry_evidence(
                    latch.timestamp, latch.angular_velocity_timestamp_sample,
                    latch.local_position_timestamp_sample, data["/eso/pregme/full_pairing"],
                    fault_time, cfg.get("input_match_tolerance_us", 0),
                )
            )
            test(
                "fault_class",
                latch and (latch.fault_flags & expected or observer_expired or envelope_rejected
                           or causal_position_expired),
            )
            test(
                "fault_event_recorded",
                latch
                and any(
                    abs(r.timestamp - latch.timestamp) < 16000
                    and r.requested_mode == mode
                    and r.fault_flags & 1048576
                    for r in events
                ),
            )
            test(
                "latched",
                latch and all(not r.output_enabled for r in post if r.timestamp >= latch.timestamp),
            )
            if mode == 3:
                test(
                    "paired_stop",
                    latch
                    and max(
                        r.timestamp for r in [*thrust, *torque, *data[IN + "offboard_control_mode"]]
                    )
                    <= latch.timestamp + 16000
                    and land
                    and land.timestamp - latch.timestamp < 1.5e6,
                )
            else:
                fallback = [
                    r
                    for r in alloc
                    if phases["restore"] + 1200000 < r.timestamp < phases["mission_loss"]
                ]
                test(
                    "native_recovered",
                    len(fallback) > 10 and all(not r.accepting and r.blend == 0 for r in fallback),
                )
    if mode == 3 and latch is None:
        test(
            "planned_exit",
            f["terminal_mode"] == 3
            and land
            and 0 < (land.timestamp - phases["mission_loss"]) * 1e-6 < 1.5,
        )
    eso, sliding, margin = observer_curves(data, nominated, mode, t0, test, cfg)
    resource = np.asarray(f["resource"])
    cpu = 100 * np.diff(resource[:, 2]) / np.diff(resource[:, 1])
    cpu_grid = np.interp(GRID, (resource[1:, 0] - t0) * 1e-6, cpu)
    incident = [
        r
        for r in fault_rows
        if fault_time <= r.timestamp < phases["restore"]
        and (land is None or r.timestamp < land.timestamp)
    ]
    longest = 0.0
    begin = None
    for r in incident:
        if max(abs(np.array(residual(r)))) > 0.05:
            if begin is None:
                begin = r.timestamp
            longest = max(longest, (r.timestamp - begin) * 1e-6)
        else:
            begin = None
    if mode >= 2 and longest >= 0.26:
        test("sustained_allocation_fallback", latch is not None)
    after_pulse = np.flatnonzero((GRID >= 16.5) & (GRID < 21))
    unsettled = after_pulse[e[after_pulse] > 0.05]
    settled = int(unsettled[-1]) + 1 if len(unsettled) else int(after_pulse[0])
    late_settling = float(GRID[settled] - 16.5) if settled <= after_pulse[-1] else None
    motor_sat = np.array([r.actuator_saturation[:4] for r in fault_rows])
    (
        first_truth,
        first_q,
        landed_tilt,
        world_e,
        applied_force,
        applied_torque,
        attitude_outcome,
        tilt,
    ) = truth_error(directory, f, desired, veh, land, test)
    hardware, actual_axis, motor_deficit = check_motor_authority(
        directory, f, fault_rows, land, latch, test
    )
    mix = matrix_from_rotors(hardware["geometry"])
    by_sample = {
        r.timestamp_sample: r.control[:4]
        for r in rows_between(data[OUT + "actuator_motors"], t0, *SCORE)
    }
    matched_errors = [
        float(max(abs(mix @ vectors(r) - by_sample[r.timestamp_sample])))
        for r in rows_between(alloc, t0, *SCORE)
        if r.timestamp_sample in by_sample
    ]
    test("motor_reconstruction", len(matched_errors) > 100 and max(matched_errors) < 3e-5)
    scaled = np.abs(axes) / (limits if mode == 3 else 1.0)
    touched = np.any(scaled >= 0.999, axis=1)
    stats = dict(
        seed=f["seed"],
        mode=mode,
        fault=f["fault"],
        checks=checks,
        bag_sha256=digest(bag),
        samples=len(nominated),
        rejection_stages=rejected_stages,
        motor_reconstruction_samples=len(matched_errors),
        motor_reconstruction_max_error=max(matched_errors, default=None),
        offboard_loss_s=float(params["COM_OF_LOSS_T"]),
        t0=t0,
        origin=origin,
        initial=f["initial"],
        hashes=manifest["hashes"],
        firmware=manifest["firmware_sha256"],
        px4=manifest["px4_head"],
        load_jitter_ms=round(load_jitter * 1000, 3),
        reference_max_error=float(ref_error),
        rms_m=rms,
        peak_m=peak,
        force_step_ratio=applied_force,
        torque_step_ratio=applied_torque,
        truth_initial=[*map(float, first_truth), *map(float, first_q)],
        truth_rms_m=float(np.sqrt(np.mean(world_e[SCORED] ** 2))),
        upright_tilt_rad=landed_tilt,
        source_ulg_sha256=hardware["source_ulg_sha256"],
        induced_residual_max=actual_axis.tolist(),
        motor_shortfall_max=motor_deficit.tolist(),
        settling_s=late_settling,
        fault_motor_rail_samples=np.count_nonzero(motor_sat, axis=0).tolist(),
        steady_m=float(np.mean(e[(GRID >= 19) & (GRID < 21)])),
        rms_yaw_rad=float(np.sqrt(np.mean(ye[SCORED] ** 2))),
        rms_axes_m=np.sqrt(np.mean(err[SCORED] ** 2, axis=0)).tolist(),
        wrench_max_abs=np.max(abs(axes), axis=0).tolist(),
        delta_max_abs=np.max(abs(delta), axis=0).tolist(),
        wrench_tv=np.sum(abs(np.diff(axes, axis=0)), axis=0).tolist(),
        rail_fraction=float(np.mean(touched)),
        residual_peak=residual_peak,
        fault_residual_peak=np.max(abs(fault_res), axis=0).tolist(),
        residual_over_limit_s=longest,
        stop_ms=None if latch is None else (latch.timestamp - fault_time) * 0.001,
        reason=None if latch is None else latch.reason,
        land_ms=None if not land else (land.timestamp - fault_time) * 0.001,
        cpu_percent=float(np.mean(cpu_grid[SCORED])),
        rss_mib=float(max(resource[:, 3])),
        status_max_gap_ms=float(max(np.diff([s.timestamp for s in nominated])) * 0.001),
    )
    if mode == 3:
        active = [r for r in status if r.active_mode == 3 and r.output_enabled]
        demand = np.array(
            [
                [
                    *np.divide(r.torque_demand_frd_nm, cfg["torque_nm_per_unit"]),
                    np.linalg.norm(r.thrust_demand_ned_n) / cfg["thrust_n_per_unit"],
                ]
                for r in active
            ]
        )
        actual = np.array([[*r.torque_setpoint_frd, -r.thrust_setpoint_frd[2]] for r in active])
        stats["demand_clipped_samples"] = np.sum(abs(demand) > limits, axis=0).tolist()
        stats["limited_output_samples"] = int(
            np.count_nonzero(np.max(abs(demand - actual), axis=1) > 1e-5)
        )
        stats["position_min_margin_m"] = np.min(
            [r.position_envelope_margin_m for r in active], axis=0
        ).tolist()
        stats["attitude_min_margin"] = np.min(
            [r.attitude_envelope_margin for r in active], axis=0
        ).tolist()
    stats.update(attitude_outcome)
    fault_commands = rows_between(alloc, fault_time, 0, 1.35)
    fault_max = np.max(abs(np.array([vectors(r) for r in fault_commands])), axis=0)
    stats["fault_wrench_max_abs_including_handover"] = fault_max.tolist()
    stats["native_wrench_over_one_samples_in_fault"] = sum(
        max(abs(np.array([*r.native_torque, r.native_thrust_z]))) > 1.00001 for r in fault_commands
    )
    stats["native_wrench_over_one_samples_in_fault"] = int(
        stats["native_wrench_over_one_samples_in_fault"]
    )
    all_motors = np.array([r.control[:4] for r in data[OUT + "actuator_motors"]])
    published = all_motors[np.isfinite(all_motors)]
    test(
        "actuator_limits_all_phases",
        len(published) > 400 and np.min(published) >= 0.0 and np.max(published) <= 1.0,
    )
    stats["ticks_over_control_timeout"] = int(
        sum(np.diff([s.timestamp for s in nominated]) > cfg["maximum_period_s"] * 1e6)
    )
    stats["cpu_peak_percent"] = float(np.max(cpu))
    if mode in (1, 2, 3):
        est_increment = np.mean(eso[(GRID >= 13) & (GRID < 14.8), :3], axis=0) - np.mean(
            eso[(GRID >= 10) & (GRID < 11), :3], axis=0
        )
        expected = np.array([-0.18, 0.30, 0.20]) / 2.1043
        stats["wind_window_eso_increment_m_s2"] = est_increment.tolist()
        stats["wind_window_increment_minus_applied_m_s2"] = (est_increment - expected).tolist()
    curves = dict(
        tilt=tilt,
        error=e,
        truth_error=world_e,
        yaw=ye,
        cmd=sample(alloc, "timestamp", vectors, t0),
        res=sample(raw, "timestamp", residual, t0),
        eso=eso,
        sliding=sliding,
        margin=margin,
        cpu=cpu_grid,
    )
    for name, mask in (
        ("takeoff", (GRID >= 0) & (GRID < 6)),
        ("hover", (GRID >= 6) & (GRID < 8)),
        ("maneuver", (GRID >= 10) & (GRID < 15)),
        ("recovery", (GRID >= 16.5) & (GRID < 21)),
    ):
        stats.setdefault("phase_rms_m", {})[name] = float(np.sqrt(np.mean(e[mask] ** 2)))
    if include_torque_diagnostic and "wrench_audit" in manifest:
        from analyze_torque_response import analyze as analyze_torque
        if not (directory / "wrench_audit.csv").is_file():
            raise ValueError("Manifest requires missing physics wrench evidence")
        diagnostic = analyze_torque(directory)
        stats["torque_response_diagnostic"] = diagnostic
        test("external_torque_physics_response",
             all(row["physical_load_verified"] for row in diagnostic["edges"]))
        # A supplementary positive result must never erase the frozen raw failure.
    return stats, curves


def paired_blocks(trials):
    for seed in CASES:
        block = [s for s, _ in trials if s["seed"] == seed]
        if sorted(s["mode"] for s in block) != list(range(4)):
            raise ValueError(f"Missing or duplicated mode in seed {seed}")
        anchor = block[0]
        for row in block:
            row["checks"]["paired_inputs"] = bool(
                row["origin"] == anchor["origin"]
                and row["hashes"] == anchor["hashes"]
                and row["offboard_loss_s"] == 0.5
                and row["firmware"] == anchor["firmware"]
                and row["fault"] == CASES[seed]
                and np.max(abs(np.subtract(row["truth_initial"], anchor["truth_initial"]))) < 1e-4
            )


def main():
    from x500_t13_report import markdown, plot

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data", type=Path, help="raw campaign after packaging or extracted archives")
    parser.add_argument("docs", type=Path, help="report output directory")
    args = parser.parse_args()
    trials = []
    unreadable = []
    for seed in CASES:
        for mode in range(4):
            print(f"Replaying {seed}/{mode}", flush=True)
            try:
                trial = replay(args.data / str(seed) / str(mode))
                if (trial[0]["seed"], trial[0]["mode"]) != (seed, mode):
                    raise ValueError("Metadata mismatch")
            except (OSError, IndexError, KeyError, ValueError, StopIteration, sqlite3.Error) as exc:
                unreadable.append(f"- {seed}／{mode} — {type(exc).__name__} {exc}")
                continue
            trials.append(trial)
    if unreadable:
        args.docs.mkdir(parents=True, exist_ok=True)
        (args.docs / "m8_t13_report.md").write_text(
            "\n".join(
                [
                    "# M8／T13 四模式 x500 SITL 验收",
                    "",
                    f"**未通过。** 可回放 {len(trials)}／{len(CASES)*4} 场。以下证据缺失或无效。",
                    "",
                    *unreadable,
                    "",
                ]
            )
        )
        raise SystemExit("Incomplete T13 evidence")
    paired_blocks(trials)
    rows = [r for r, _ in trials]
    plot(args.docs / "figures", GRID, trials)
    metrics = args.docs / "evidence/t13/metrics.json"
    metrics.parent.mkdir(parents=True, exist_ok=True)
    metrics.write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
    supplements = {}
    for label, seed in (("fixture-pilot", 1304), ("short-loss", 1303)):
        directory = args.data / label / str(seed) / "3"
        if directory.is_dir():
            supplements[label] = replay(directory)[0]
    (metrics.parent / "supplementary.json").write_text(
        json.dumps(supplements, indent=2, allow_nan=False) + "\n"
    )
    (args.docs / "m8_t13_report.md").write_text(markdown(rows, supplements))
    failures = [(s["seed"], s["mode"], k) for s in rows for k, v in s["checks"].items() if not v]
    if failures:
        raise SystemExit(f"T13 failed: {failures}")
    print(f"T13 PASS: {len(rows)} paired flights")


if __name__ == "__main__":
    main()
