"""Tri M2 独立数值预期、参考分段和论文式 (10)–(12)、(22)–(24) 回代。"""

from dataclasses import replace
from itertools import product
import json
from pathlib import Path
import shutil

import numpy as np
import pytest

from tools.pregme_reference.equations import load_paper_default
from tools.pregme_reference.generate_tri_m2 import project_closed_loop, strict_initial_conditions, vector, write_cases
from tools.pregme_reference.tri import PositionSegments, Reference, candidate, native_inputs


DATA = Path(__file__).parent / "data"
ZERO = np.zeros(3)
REF = Reference(100, ZERO, ZERO, ZERO, 0.0, 0.0)


def test_reference_matrix():
    for x, y in product([0.2, np.nan, np.inf, -np.inf], repeat=2):
        expected = "Invalid"
        if np.isfinite([x, y]).all():
            expected = "Complete"
        if np.isnan([x, y]).all():
            expected = "HorizontalPositionUnset"
        assert replace(REF, position_ned_m=[x, y, 0]).kind() == expected
    for xy, bad, index in product(([1, 2], [np.nan, np.nan]), (np.nan, np.inf, -np.inf), range(9)):
        values = np.zeros(9)
        values[index] = bad
        ref = Reference(100, [*xy, values[0]], values[1:4], values[4:7], *values[7:])
        assert ref.kind() == "Invalid"
    for invalid in (0, -1, 1.5, True, 2**64):
        assert replace(REF, timestamp_us=invalid).kind() == "Invalid"


def test_segment_cases_and_new_initial_conditions(tmp_path):
    write_cases(tmp_path)
    name = "tri_cases_v1.json"
    assert (DATA / name).read_bytes() == (tmp_path / name).read_bytes()
    cases = json.loads((DATA / name).read_text())
    states = cases["segments"]
    assert [s["status"] for s in states] == (
        ["initialized", "integrated"] + ["HorizontalPositionUnset"] * 3
        + ["initialized", "integrated"] + ["Invalid"] * 3
        + ["initialized", "duplicate", "integrated", "invalid_input", "outside_envelope", "initialized"]
    )
    assert [s["reference"]["velocity_ned_m_s"][0] for s in states[2:5]] == [0.25, -0.25, 0]
    for s in states:
        values = s["values"]
        if s["status"] == "initialized":
            assert values["elapsed_s"] == 0
            assert values["h_ned_m_s"] == s["sample"]["velocity"]
            assert values["error_m"] == values["beta_m"]
            for key in ("z_m", "sliding_m_s", "innovation_ned_m_s", "disturbance_hat_ned_m_s2"):
                np.testing.assert_array_equal(values[key], ZERO)
        elif s["status"] == "integrated":
            assert values["elapsed_s"] == 0.01
        else:
            assert values is None
    assert states[5]["values"]["error_m"] == [0, 0, 0]
    assert states[5]["values"]["beta_dot_m_s"] == [0.1, -0.08, 0.04]
    # 式 (9) 首拍，β̈(0) = -7 ė(0)，此时 Δ̂ 和 s 为零。
    np.testing.assert_allclose(states[5]["values"]["t_vec_ned_n"],
                               7.72 * np.array([0.5, -0.46, 9.80665 + 0.28]), atol=1e-13, rtol=0)


def test_two_clocks_duplicate_and_fault_reset():
    segments = PositionSegments(load_paper_default())

    def tick(s, t, velocity=ZERO):
        return segments.update(s, replace(REF, timestamp_us=t), ZERO, velocity, [0, 0, -0.5], ZERO)

    assert tick(0, 1).status == "invalid_timestamp"
    assert tick(10000, 200).status == "initialized"
    assert tick(10000, 200, [np.nan] * 3).status == "duplicate"
    assert tick(11000, 300).values["elapsed_s"] == 0.001
    assert tick(161000, 400).values["elapsed_s"] == 0.151
    assert tick(161999, 500).status == "dt_out_of_range"
    assert tick(170000, 600).status == "initialized"
    assert tick(320001, 700).status == "dt_out_of_range"
    assert tick(330000, 800).status == "initialized"
    assert tick(329999, 900).status == "timestamp_regression"
    assert tick(340000, 1000).status == "initialized"
    assert tick(350000, 999).status == "timestamp_regression"
    assert tick(360000, 1100).status == "initialized"


def test_tri_direction_sign_and_scale():
    cases = json.loads((DATA / "tri_cases_v1.json").read_text())["wrenches"]
    diagnostics = [[24.5, -49, -98], [-49, -24.5, -98], [24.5, 49, 98]]
    for row, diagnostic in zip(cases[:3], diagnostics, strict=True):
        raw = row["candidate"]
        assert raw["force_frd_n"] == diagnostic
        assert raw["thrust_ned"] == [0.125, -0.25, -0.5]
        assert raw["torque_frd"] == [0.125, -0.25, 0.5]
        assert row["known"]["torque_frd_nm"] == [4.75, -9.5, 12.5]
        np.testing.assert_allclose(row["known"]["acceleration_ned_m_s2"],
                                   [3.0625, -6.125, -2.44335], atol=1e-14, rtol=0)
    down, unit, outside = cases[3:]
    assert down["candidate"]["positive_down"]
    assert down["candidate"]["thrust_ned"][2] == 0.5
    assert down["known"]["acceleration_ned_m_s2"] == [3.0625, -6.125, 9.80665]
    assert not unit["candidate"]["positive_down"]
    assert unit["candidate"]["outside_unit_range"] == [False] * 6
    assert outside["candidate"]["outside_unit_range"] == [True, False, True, False, True, True]
    assert outside["known"] is None
    assert outside["candidate"]["thrust_ned"][0] > 1


@pytest.mark.parametrize("bad", [1.00001, -1.01, np.nan, -np.inf, np.inf])
def test_native_rejects_bad_axis(bad):
    for i in range(6):
        inputs = np.zeros(6)
        inputs[i] = bad
        with pytest.raises(ValueError):
            native_inputs(inputs[:3], inputs[3:])


def test_rotation_and_units():
    for rotation in (np.eye(2), -np.eye(3), np.ones((3, 3)), np.full((3, 3), np.nan)):
        with pytest.raises(ValueError):
            candidate(ZERO, ZERO, rotation)
    # 标称悬停向量映到分配器尺度后，不能再当成标称模型的已知加速度。
    raw = candidate([0, 0, 7.72 * 9.80665], ZERO, np.eye(3))
    u, _ = native_inputs(raw.thrust_ned, raw.torque_frd)
    np.testing.assert_allclose(u, [0, 0, 9.80665 * (1 - 7.72 / 8)], atol=1e-14, rtol=0)


def test_every_projection_and_sampled_inequality(closed_loop_dir, tmp_path):
    for path in closed_loop_dir.glob("*.csv"):
        shutil.copyfile(path, tmp_path / path.name)
    pos, att, axes = project_closed_loop(tmp_path)
    np.testing.assert_allclose(axes[:, :3], -vector(pos, "force_ned_n") / 196, rtol=1e-15)
    np.testing.assert_allclose(axes[:, 3:], vector(att, "torque_frd_n_m") / [38, 38, 25], rtol=1e-15)
    metrics = json.loads((tmp_path / "tri_metrics_v1.json").read_text())
    assert metrics["samples"] == 1601
    assert metrics["outside_count"] == [0] * 6 and metrics["positive_down_count"] == 0
    for channel, expected in (("position", 2.73), ("attitude", 1.10)):
        assert metrics[channel]["touches_or_exits"] == 0
        assert metrics[channel]["first_s"] == metrics[channel]["settled_s"] == expected
        assert metrics[channel + "_bounds"]["min_z_slack"] > 0
        assert metrics[channel + "_bounds"]["min_triangle_slack"] > 0
    # 保留全段单一 δ 的不足，不能误当作已证明的充分条件。
    assert metrics["position_bounds"]["min_sufficient_margin"] < 0
    assert metrics["attitude_bounds"]["min_sufficient_margin"] > 0

    # 依据式 (1)、(17) 直接构造瞬时导数。闭环夹具 Rd 恒等，ωd 及其导数为零。
    dv = vector(pos, "true_disturbance_ned_m_s2")
    dw = vector(att, "true_disturbance_frd_rad_s2")
    acc = [0, 0, 9.80665] - vector(pos, "force_ned_n") / 7.72 + dv
    sp_dot = acc - vector(pos, "beta_ddot_ned_m_s2") + 3 * vector(pos, "z_dot_ned_m_s")
    w = vector(att, "angular_velocity_frd_rad_s")
    inertia = np.array([0.48, 0.48, 0.70])
    w_dot = (vector(att, "torque_frd_n_m") - np.cross(w, inertia * w)) / inertia + dw
    q0, qv = att["q0"][:, None], vector(att, "qv")

    def apply_q(x):
        return q0 * x + np.cross(qv, x)

    q0_dot = -0.5 * np.sum(qv * w, axis=1, keepdims=True)
    qv_ddot = 0.5 * (apply_q(w_dot) + q0_dot * w + np.cross(0.5 * apply_q(w), w))
    sq_dot = qv_ddot - vector(att, "beta_ddot_s_inv2") + [14, 14, 10] * vector(att, "z_dot_s_inv")
    for s, derivative, gain, residual, angular in (
        (vector(pos, "sliding_ned_m_s"), sp_dot, [3, 3, 3], dv - vector(pos, "disturbance_hat_ned_m_s2"), False),
        (vector(att, "sliding_s_inv"), sq_dot, [12, 12, 10], dw - vector(att, "disturbance_hat_frd_rad_s2"), True),
    ):
        correction = 0.5 * apply_q(residual) if angular else residual
        np.testing.assert_allclose(derivative, -s * gain + correction, rtol=0, atol=1e-13)
        norm = np.linalg.norm(s, axis=1)
        bound = -min(gain) * norm**2 + np.linalg.norm(residual, axis=1) * norm
        assert np.all(np.sum(s * derivative, axis=1) <= bound + 1e-13)


def test_sufficient_conditions_are_strict():
    # M1 审查 B 的标量反例。分母为零和两种等号都必须拒绝。
    assert strict_initial_conditions(1, 0.5, 0.25, -0.75, 2)
    assert not strict_initial_conditions(1, 0.5, 0.25, 0.75, 1)
    assert not strict_initial_conditions(1, 0.5, 0.5, 0, 2)
    assert not strict_initial_conditions(0.25, 0.5, 0.25, 0, 2)
