"""Versioned reader and sample-by-sample PreGME equation verifier for FullControlTrace / FullControlTraceV2."""

import math
import numpy as np
from scipy.spatial.transform import Rotation

GRAVITY = 9.80665


def read_trace_stream(bag_data):
    """Return ('v2', rows) when FullControlTraceV2 is recorded, otherwise ('v1', rows)."""
    v2 = bag_data.get("/eso/pregme/full_trace_v2", [])
    if v2:
        return "v2", v2
    return "v1", bag_data.get("/eso/pregme/full_trace", [])


def _envelope(rho_0, rho_inf, rate_l, elapsed):
    return (rho_0 - rho_inf) * np.exp(-rate_l * elapsed) + rho_inf


def _preset(beta0, beta_dot0, rate_l, rate_c, t):
    b = rate_l * beta0 + beta_dot0
    exp_lt = np.exp(-rate_l * t)
    small = rate_c < 1e-6
    safe_c = np.where(small, 1.0, rate_c)
    one_minus = -np.expm1(-safe_c * t)
    beta_gen = (beta0 + (b / safe_c) * one_minus) * exp_lt
    beta_dot_gen = (
        -rate_l * beta0 * exp_lt
        + b * np.exp(-(rate_l + safe_c) * t)
        - (b * rate_l / safe_c) * one_minus * exp_lt
    )
    beta_ddot_gen = (
        (rate_l**2) * beta0 * exp_lt
        - b * (2.0 * rate_l + safe_c) * np.exp(-(rate_l + safe_c) * t)
        + (b * (rate_l**2) / safe_c) * one_minus * exp_lt
    )
    lin = beta0 + b * t
    beta_lim = lin * exp_lt
    beta_dot_lim = (b - rate_l * lin) * exp_lt
    beta_ddot_lim = ((rate_l**2) * lin - 2.0 * rate_l * b) * exp_lt
    return (
        np.where(small, beta_lim, beta_gen),
        np.where(small, beta_dot_lim, beta_dot_gen),
        np.where(small, beta_ddot_lim, beta_ddot_gen),
    )


def _skew(v):
    return np.array(
        [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]], dtype=float
    )


def _quat_to_rot(wxyz):
    q = np.asarray(wxyz, dtype=float)
    q = q / np.linalg.norm(q)
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def _tracking_defaults(section, is_attitude=False):
    default_rho0 = [0.4, 0.4, 0.4] if is_attitude else [3.0, 3.0, 3.0]
    default_rho_inf = [0.06, 0.06, 0.06] if is_attitude else [0.05, 0.05, 0.05]
    default_l = [1.0, 1.0, 1.0]
    default_c = [5.0, 5.0, 5.0]
    default_lambda = [14.0, 14.0, 10.0] if is_attitude else [3.0, 3.0, 3.0]
    default_gain = [12.0, 12.0, 10.0] if is_attitude else [3.0, 3.0, 3.0]
    return (
        np.asarray(section.get("rho_0", default_rho0), dtype=float),
        np.asarray(section.get("rho_inf", default_rho_inf), dtype=float),
        np.asarray(section.get("l", default_l), dtype=float),
        np.asarray(section.get("preset_c", default_c), dtype=float),
        np.asarray(section.get("lambda", default_lambda), dtype=float),
        np.asarray(section.get("gain", default_gain), dtype=float),
    )


def verify_full_trace_v2(rows, cfg, expected_mode=3, sent_keys=None):
    """Independently reconstruct every PreGME control variable from FullControlTraceV2."""
    assert rows, "Empty FullControlTraceV2 stream"
    mass = float(cfg["mass_kg"])
    inertia = np.diag(np.asarray(cfg["inertia_diagonal_kg_m2"], dtype=float))
    scales = np.array([*cfg["torque_nm_per_unit"], cfg["thrust_n_per_unit"]], dtype=float)
    limits = np.array([*cfg["torque_limit"], cfg["thrust_limit"]], dtype=float)
    rates = np.array([*cfg["torque_rate_per_s"], cfg["thrust_rate_per_s"]], dtype=float)
    pos_rho0, pos_rho_inf, pos_l, pos_c, pos_lam, pos_k = _tracking_defaults(
        cfg.get("position", {}), is_attitude=False
    )
    att_rho0, att_rho_inf, att_l, att_c, att_lam, att_k = _tracking_defaults(
        cfg.get("attitude", {}), is_attitude=True
    )

    if sent_keys is not None:
        assert [r.timestamp_sample for r in rows if r.sent] == list(sent_keys)

    pos_init = None
    att_init = None
    previous_wrench = None
    previous_sample_us = None
    valid_count = 0
    max_force_err = 0.0
    max_torque_err = 0.0
    max_norm_err = 0.0

    for r in rows:
        assert r.mode == expected_mode
        if expected_mode == 1:
            assert not r.sent, "Shadow mode must never mark a candidate as sent"
        if not r.candidate_valid:
            assert not r.sent
            pos_init = None
            att_init = None
            previous_wrench = None
            previous_sample_us = None
            continue

        valid_count += 1
        assert r.position_eso_valid and r.attitude_eso_valid
        assert r.position_sample > 0 and r.attitude_sample > 0
        t = float(r.elapsed_s)
        dt = float(r.dt_s)
        assert dt > 0.0 and t >= 0.0

        pos_err = np.asarray(r.position_ned_m) - np.asarray(r.reference_position_ned_m)
        vel_err = np.asarray(r.velocity_ned_m_s) - np.asarray(r.reference_velocity_ned_m_s)
        np.testing.assert_allclose(r.position_error_ned_m, pos_err, atol=1e-6, rtol=0)
        np.testing.assert_allclose(r.velocity_error_ned_m_s, vel_err, atol=1e-6, rtol=0)

        p_beta0 = np.asarray(getattr(r, "position_beta0_m", pos_err), dtype=float)
        p_beta_dot0 = np.asarray(getattr(r, "position_beta_dot0_m_s", vel_err), dtype=float)
        if t == 0.0:
            np.testing.assert_allclose(p_beta0, pos_err, atol=1e-6, rtol=0)
            np.testing.assert_allclose(p_beta_dot0, vel_err, atol=1e-6, rtol=0)
            pos_init = (p_beta0.copy(), p_beta_dot0.copy())
        elif pos_init is not None:
            np.testing.assert_allclose(p_beta0, pos_init[0], atol=1e-9, rtol=0)
            np.testing.assert_allclose(p_beta_dot0, pos_init[1], atol=1e-9, rtol=0)
        else:
            pos_init = (p_beta0.copy(), p_beta_dot0.copy())

        pos_env = _envelope(pos_rho0, pos_rho_inf, pos_l, t)
        pos_beta, pos_beta_dot, pos_beta_ddot = _preset(pos_init[0], pos_init[1], pos_l, pos_c, t)
        np.testing.assert_allclose(r.position_envelope_m, pos_env, atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(
            r.position_envelope_margin_m, pos_env - np.abs(pos_err), atol=1e-9, rtol=1e-9
        )
        np.testing.assert_allclose(r.position_beta_m, pos_beta, atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(r.position_beta_dot_m_s, pos_beta_dot, atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(r.position_beta_ddot_m_s2, pos_beta_ddot, atol=1e-8, rtol=1e-8)

        z_p = pos_err - pos_beta
        z_p_dot = vel_err - pos_beta_dot
        s_p = z_p_dot + pos_lam * z_p
        force = mass * (
            np.array([0.0, 0.0, GRAVITY])
            + np.asarray(r.position_disturbance_ned_m_s2)
            - np.asarray(r.reference_acceleration_ned_m_s2)
            - pos_beta_ddot
            + pos_lam * z_p_dot
            + pos_k * s_p
        )
        np.testing.assert_allclose(r.position_sliding_ned_m_s, s_p, atol=1e-9, rtol=1e-9)
        max_force_err = max(max_force_err, float(np.max(np.abs(force - np.asarray(r.force_ned_n)))))
        assert max_force_err < 1e-8, max_force_err

        # Desired rotation and relative quaternion kinematics
        b3 = force / np.linalg.norm(force)
        heading = np.array([math.cos(r.reference_yaw_ned_rad), math.sin(r.reference_yaw_ned_rad), 0.0])
        b2 = np.cross(b3, heading)
        b2 /= np.linalg.norm(b2)
        b1 = np.cross(b2, b3)
        r_des = np.column_stack([b1, b2, b3])
        r_qd = _quat_to_rot(r.desired_quaternion_wxyz)
        np.testing.assert_allclose(r_qd, r_des, atol=1e-9, rtol=1e-9)

        r_act = _quat_to_rot(r.attitude_wxyz)
        r_err = r_des.T @ r_act
        q_xyzw = Rotation.from_matrix(r_err).as_quat()
        q_wxyz = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
        if q_wxyz[0] < 0.0:
            q_wxyz = -q_wxyz
        omega = np.asarray(r.angular_velocity_frd_rad_s, dtype=float)
        omega_d = np.asarray(r.desired_omega_frd_rad_s, dtype=float)
        omega_d_dot = np.asarray(r.desired_omega_dot_frd_rad_s2, dtype=float)
        ref_in_body = r_err.T @ omega_d
        omega_err = omega - ref_in_body
        q_mat = q_wxyz[0] * np.eye(3) + _skew(q_wxyz[1:])
        qv_dot = 0.5 * (q_mat @ omega_err)
        np.testing.assert_allclose(r.attitude_error_qv, q_wxyz[1:], atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(r.attitude_error_qv_dot_per_s, qv_dot, atol=1e-8, rtol=1e-8)

        a_beta0 = np.asarray(getattr(r, "attitude_beta0", q_wxyz[1:]), dtype=float)
        a_beta_dot0 = np.asarray(getattr(r, "attitude_beta_dot0_per_s", qv_dot), dtype=float)
        if t == 0.0:
            np.testing.assert_allclose(a_beta0, q_wxyz[1:], atol=1e-8, rtol=0)
            np.testing.assert_allclose(a_beta_dot0, qv_dot, atol=1e-8, rtol=0)
            att_init = (a_beta0.copy(), a_beta_dot0.copy())
        elif att_init is not None:
            np.testing.assert_allclose(a_beta0, att_init[0], atol=1e-9, rtol=0)
            np.testing.assert_allclose(a_beta_dot0, att_init[1], atol=1e-9, rtol=0)
        else:
            att_init = (a_beta0.copy(), a_beta_dot0.copy())
        att_env = _envelope(att_rho0, att_rho_inf, att_l, t)
        att_beta, att_beta_dot, att_beta_ddot = _preset(att_init[0], att_init[1], att_l, att_c, t)
        np.testing.assert_allclose(r.attitude_envelope, att_env, atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(
            r.attitude_envelope_margin, att_env - np.abs(q_wxyz[1:]), atol=1e-9, rtol=1e-9
        )
        np.testing.assert_allclose(r.attitude_beta, att_beta, atol=1e-9, rtol=1e-9)
        np.testing.assert_allclose(r.attitude_beta_dot_per_s, att_beta_dot, atol=1e-8, rtol=1e-8)
        np.testing.assert_allclose(r.attitude_beta_ddot_per_s2, att_beta_ddot, atol=1e-7, rtol=1e-7)

        q0_dot = -0.5 * float(q_wxyz[1:] @ omega_err)
        q_dot_mat = q0_dot * np.eye(3) + _skew(qv_dot)
        gyro = np.linalg.solve(inertia, np.cross(omega, inertia @ omega))
        ref_rate_dot = -np.cross(omega, ref_in_body) + (r_act.T @ r_des @ omega_d_dot)
        f_q = 0.5 * (q_dot_mat @ omega_err - q_mat @ (gyro + ref_rate_dot))
        z_q = q_wxyz[1:] - att_beta
        z_q_dot = qv_dot - att_beta_dot
        s_q = z_q_dot + att_lam * z_q
        rhs = (
            -f_q
            - 0.5 * (q_mat @ np.asarray(r.attitude_disturbance_frd_rad_s2))
            + att_beta_ddot
            - att_lam * z_q_dot
            - att_k * s_q
        )
        torque = 2.0 * (inertia @ np.linalg.solve(q_mat, rhs))
        np.testing.assert_allclose(r.attitude_sliding_per_s, s_q, atol=1e-8, rtol=1e-8)
        max_torque_err = max(max_torque_err, float(np.max(np.abs(torque - np.asarray(r.torque_frd_nm)))))
        assert max_torque_err < 1e-8, max_torque_err

        raw = np.array([*torque, np.linalg.norm(force)]) / scales
        np.testing.assert_allclose(r.raw_wrench, raw, atol=1e-10, rtol=1e-10)
        target = np.clip(raw, -limits, limits)
        headroom = min(target[3], 1.0 - target[3])
        torque_l1 = float(np.sum(np.abs(target[:3])))
        if torque_l1 > headroom:
            target[:3] *= headroom / torque_l1
        prev_field = getattr(r, "previous_wrench", None)
        adjacent = (
            previous_sample_us is not None
            and abs((int(r.timestamp_sample) - int(previous_sample_us)) * 1e-6 - dt) < 1e-6
        )
        if prev_field is not None:
            prev_arr = np.asarray(prev_field, dtype=float)
            if previous_wrench is not None and t > 0.0 and adjacent:
                np.testing.assert_allclose(prev_arr, previous_wrench, atol=1e-7, rtol=0)
            previous_wrench = prev_arr
        elif previous_wrench is None:
            previous_wrench = np.zeros(4, dtype=float)
        needed = float(np.max(np.abs(target - previous_wrench) / rates))
        fraction = min(1.0, dt / needed) if needed > dt else 1.0
        expected_cand = previous_wrench + fraction * (target - previous_wrench)
        max_norm_err = max(
            max_norm_err, float(np.max(np.abs(expected_cand - np.asarray(r.candidate_wrench))))
        )
        assert max_norm_err < 2e-6, max_norm_err
        if r.sent or expected_mode == 1:
            previous_wrench = np.asarray(r.candidate_wrench, dtype=float)
            previous_sample_us = int(r.timestamp_sample)

    return {
        "trace_version": "v2",
        "trace_samples": len(rows),
        "valid_candidate_samples": valid_count,
        "max_force_reconstruction_error_n": max_force_err,
        "max_torque_reconstruction_error_nm": max_torque_err,
        "max_wrench_reconstruction_error": max_norm_err,
    }
