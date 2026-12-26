"""大横滚离线核对，拒绝非因果参考和不足以建模的样本。"""
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.check_roll300_direct import CUTOFF_HZ, compile_driver, frame_stream, summarize


def state():
    zero = [0., 0., 0.]
    return SimpleNamespace(
        timestamp=100000, local_position_timestamp_sample=98000, angular_velocity_timestamp_sample=99000,
        attitude_timestamp_sample=99000, reference_position_ned=zero, position_ned=zero, velocity_ned=zero,
        angular_velocity_frd=zero, position_eso_disturbance_hat_ned_m_s2=zero,
        attitude_eso_disturbance_hat_frd_rad_s2=zero, attitude_wxyz=[0., 1., 0., 0.])


def test_reference_matching_and_rejections():
    m = state()
    q = np.array([[0., 1., 0., 0.]] * 4)
    ts = [76000, 86000, 96000, 106000]
    stream, skew = frame_stream([m], 100000, ts, q, np.zeros(3), 60000)
    assert skew == 2000
    assert stream.count("Q ") == 3
    assert "106000" not in stream
    with pytest.raises(ValueError, match="因果"):
        frame_stream([m], 100000, [10000, 20000, 30000], q, np.zeros(3), 60000)
    with pytest.raises(ValueError, match="参考"):
        frame_stream([m], 100000, ts, q, np.ones(3), 60000)
    with pytest.raises(ValueError, match="时间戳"):
        frame_stream([m, m], 100000, ts, q, np.zeros(3), 60000)


@pytest.fixture(scope="module")
def driver():
    if not (ROOT / "install/pregme_control/lib/libpregme_shadow.a").exists():
        pytest.skip("先构建 ESO v1.16.2 安装空间")
    cfg = yaml.safe_load((ROOT / "config/shadow_dragonfly_roll300.yaml").read_text())
    sha = cfg["pregme_control"]["ros__parameters"]["shadow"]["parameter_set_sha256"]
    return [str(compile_driver()), str(ROOT / "config"), sha, str(CUTOFF_HZ)]


def test_sign_flip_and_half_turn_guard(driver):
    m = state()
    q = np.array([[0., 1., 0., 0.], [0., -1., 0., 0.]] * 2)
    ts = [76000, 86000, 96000, 106000]
    m2 = state()
    for name in vars(m2):
        if "timestamp" in name:
            setattr(m2, name, getattr(m2, name) + 20000)
    stream, _ = frame_stream([m, m2], 100000, ts, q, np.zeros(3), 60000)
    result = subprocess.run(driver, input=stream, text=True, capture_output=True, check=True)
    info = summarize(result.stdout)
    assert info["relative_attitude_peak_deg"] == 0.
    assert info["diagnostic_only_frames"] == 0
    assert info["normalized_max_abs"]["u_tx"] == 0.
    assert float(result.stdout.splitlines()[1].split(",")[8]) > 0.
    m.attitude_wxyz = [1., 0., 0., 0.]
    stream, _ = frame_stream([m], 100000, ts, q, np.zeros(3), 60000)
    rejected = subprocess.run(driver, input=stream, text=True, capture_output=True)
    assert rejected.returncode and "relative attitude rejected" in rejected.stderr


def test_envelope_rejection_is_counted_independently_of_axis_limits():
    text = ("timestamp_us,roll_s,reference_age_ms,attitude_error_deg,position_margin_m,attitude_margin,"
            "u_fx,u_fy,u_fz,u_tx,u_ty,u_tz\n"
            "1000,0.001,1,4,0.01,0.01,0,0,0,0.3,0,0\n"
            "2000,0.002,2,2,0,0.01,0,0,0,-0.9,0,0\n"
            "3000,0.003,2,3,0.02,-0.02,0,0,1.2,0.7,0,0\n")
    result = summarize(text)
    assert result["normalized_max_abs"]["u_tx"] == 0.9
    assert result["normalized_max_abs_time_s"]["u_tx"] == 0.002
    assert result["normalized_max_abs_inside_envelopes"]["u_tx"] == 0.3
    assert result["outside_unit_frames"] == 1
    assert result["position_outside_frames"] == result["attitude_outside_frames"] == 1
    assert result["diagnostic_only_frames"] == 2
