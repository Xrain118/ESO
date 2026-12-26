"""桌面片段三臂点力几何与静态截断的离线核对。"""

import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.verify_dragonfly_allocation import analyze


def test_hover_third_mount_is_reversed_but_physical_force_is_not():
    result = analyze([0, 0, -7.95 * 9.81])
    np.testing.assert_allclose(result["installed_alpha_rad"], [-math.pi/2, -math.pi/2, math.pi/2])
    np.testing.assert_allclose(result["limited_groups_frd_n"], [[0, 0, -25.9965]] * 3, atol=1e-12)
    np.testing.assert_allclose(result["residual_frd"], 0, atol=1e-12)
    assert not result["low_thrust"]


def _vertical_support(roll_deg, roll_torque_nm=0.):
    # 给定世界系向上的支撑需求，按桌面片段的 8 kg 和测试用 9.81 m/s² 转至 FRD。
    roll = math.radians(roll_deg)
    weight = 8. * 9.81
    force = (0., -weight * math.sin(roll), -weight * math.cos(roll))
    attitude = (math.cos(roll / 2), math.sin(roll / 2), 0., 0.)
    return analyze(force, (roll_torque_nm, 0., 0.), attitude_wxyz=attitude)


def test_unwrapped_roll_covers_report_and_desktop_aux_range():
    # 连续展开的机身横滚。实飞区间包含在两路 AUX 独立满量程的理论区间内。
    angles = []
    for n in range(-26560, 8441):
        result = _vertical_support(n / 100)
        assert not result["low_thrust"], n
        for flag in ("alpha_limited", "beta_limited", "thrust_limited", "singular"):
            assert not any(result[flag]), (n, flag)
        assert max(map(abs, result["residual_frd"])) < 1e-10, n
        angles.append(result["installed_alpha_rad"])
    alpha = np.rad2deg(angles)
    assert alpha.shape == (35001, 3)
    np.testing.assert_allclose(np.diff(alpha, axis=0), np.tile([-.01, -.01, .01], (35000, 1)),
                               atol=1e-10, rtol=0.)
    # 报告表 7 的两端及倒飞位。第 3 组安装相反。
    for n, expected in [(-26560, 175.6), (-23972, 149.72), (-18000, 90.),
                        (-9000, 0.), (0, -90.), (6174, -151.74), (8440, -174.4)]:
        np.testing.assert_allclose(alpha[n + 26560], [expected, expected, -expected], atol=1e-10)


def test_positive_90_branch_is_outside_reported_roll_interval():
    before, after = _vertical_support(89.9), _vertical_support(90.1)
    assert all(before["alpha_limited"]) and all(after["alpha_limited"])
    jump = after["installed_alpha_rad"][0] - before["installed_alpha_rad"][0]
    assert math.degrees(jump) == pytest.approx(358., abs=.001)


def test_moment_can_saturate_one_group_within_reported_roll_interval():
    # 合成反例。+60° 时令第 2 组的 z 分力恰好为零，y 为负，触发 α 限幅。
    result = _vertical_support(60., -8. * 9.81 * .81 / 4)
    assert result["alpha_limited"] == [False, True, False]
    assert abs(result["residual_frd"][2]) > .39
    assert abs(result["residual_frd"][3]) > .31


def test_torque_basis_signs_and_center_translation():
    # 独立对照片段的九个系数，先从质心把力矩平移至几何中心。
    force = np.array([6., -9., -72.])
    com = np.array([.05, -.07, .03])
    torque = np.array([1., -2., .3])
    d = .68
    tx, ty, tz = torque + np.cross(com, force)
    result = analyze(force, torque, com_frd=com, arm_m=d)
    h = math.sqrt(3.)
    expected = force / 3 + np.array([
        [-tz/2, h*tz/2, tx-h*ty], [tz, 0, -2*tx], [-tz/2, -h*tz/2, tx+h*ty]
    ]) / (3*d)
    np.testing.assert_allclose(result["ideal_groups_frd_n"], expected)
    np.testing.assert_allclose(result["achieved_frd"], np.r_[force, torque], atol=1e-12)


def test_randomized_pseudoinverse_and_six_axis_residual():
    rng = np.random.default_rng(17)
    for _ in range(60):
        d = rng.uniform(.3, 1.)
        com = rng.uniform(-.2, .2, 3)
        force = rng.uniform(-200, 200, 3)
        force[2] = -abs(force[2])
        torque = rng.uniform(-40, 40, 3)
        result = analyze(force, torque, com_frd=com, arm_m=d)
        assert result["pinv_max_error_n"] < 1e-10
        np.testing.assert_allclose(result["ideal_closure_error_frd"], 0, atol=1e-10)
        # 与矩阵乘法独立的逐组叉乘，包含截断后不平衡力的质心偏置项。
        limited = np.array(result["limited_groups_frd_n"])
        assert np.max(np.linalg.norm(limited, axis=1)) <= 74 + 1e-12
        angles = np.deg2rad([30., -90., 150.])
        arms = np.column_stack([d*np.cos(angles), d*np.sin(angles), np.zeros(3)])
        moments = np.cross(arms - com, limited)
        residual = np.r_[force - limited.sum(axis=0), torque - moments.sum(axis=0)]
        np.testing.assert_allclose(result["residual_frd"], residual, atol=1e-10)


def test_beta_limit_changes_vertical_as_well_as_horizontal_force():
    result = analyze([100, 0, -40])
    assert all(result["beta_limited"])
    assert not any(result["thrust_limited"])
    angle = 3.1416 / 4
    magnitude = math.hypot(100, 40)
    expected = [magnitude*math.sin(angle), 0, -magnitude*math.cos(angle)]
    np.testing.assert_allclose(result["achieved_frd"][:3], expected, atol=1e-10)


def test_alpha_limit_changes_torque_and_force():
    result = analyze([0, -40, -30], [-15*.81, 0, 0])
    assert result["alpha_limited"] == [False, True, False]
    assert not any(result["beta_limited"])
    assert abs(result["residual_frd"][2]) > .2
    assert abs(result["residual_frd"][3]) > .1


def test_pair_limit_is_twice_the_single_rotor_limit():
    result = analyze([0, 0, -240])
    assert all(result["thrust_limited"])
    np.testing.assert_allclose(result["residual_frd"], [0, 0, -18, 0, 0, 0], atol=1e-12)


def test_low_guard_uses_ned_acceleration_not_frd_force_magnitude():
    # 绕 FRD y 轴转 90°，机头指向 NED 上方。
    pitch = [math.sqrt(.5), 0., math.sqrt(.5), 0.]
    low = analyze([15.99, 0, -60], attitude_wxyz=pitch)
    assert low["low_thrust"]
    assert low["reference_az_ned_m_s2"] == pytest.approx(-15.99 / 8.)
    assert low["residual_frd"][0] == pytest.approx(15.99)
    assert not analyze([16., 0, -60], attitude_wxyz=pitch)["low_thrust"]
    protected = analyze([-20., 0, -60], attitude_wxyz=pitch)
    np.testing.assert_allclose(protected["protected_force_frd_n"], [0, 0, -60], atol=1e-12)
    assert protected["low_thrust"]
    assert protected["residual_frd"][0] == pytest.approx(-20.)


def test_pure_x_axis_has_no_unique_alpha_after_beta_limit():
    result = analyze([3, 0, -30], [-15*.81, 0, 0])
    assert result["singular"] == [False, True, False]
    assert result["achieved_frd"] is None and result["residual_frd"] is None
    # 零合力零力矩时，锁定角度不会引入虚假推力。
    assert analyze([0., 0., 0.])["residual_frd"] == [0.] * 6


@pytest.mark.parametrize("kwargs", [
    {"arm_m": 0}, {"arm_m": 1e-20}, {"arm_m": math.nan},
    {"attitude_wxyz": [0, 0, 0, 0]}, {"com_frd": [0, 0, math.inf]},
    {"torque_frd": [1, 2]},
])
def test_invalid_geometry_or_input_rejected(kwargs):
    with pytest.raises(ValueError):
        analyze([0, 0, -20], **kwargs)


def test_cli_reports_fixture_limits_and_singularity_in_json():
    path = REPO_ROOT / "tools" / "verify_dragonfly_allocation.py"
    cases = json.loads(subprocess.check_output([sys.executable, str(path), "--case", "all", "--json"]))
    assert cases["hover"]["target_frd"][2] == pytest.approx(-77.9895)
    assert cases["singular"]["residual_frd"] is None
    assert all(cases["beta-limit"]["beta_limited"])
