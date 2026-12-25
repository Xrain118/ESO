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
