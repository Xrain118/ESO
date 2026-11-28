from pathlib import Path
from types import SimpleNamespace as Row

import numpy as np
import pytest
import yaml

from tools.analyze_full_trace import read_trace_stream, verify_full_trace_v2
from tools.profile_hash import compute_profile_hash, rehash_profile_file


def _sample_cfg():
    return {
        "mass_kg": 2.0643,
        "inertia_diagonal_kg_m2": [0.0239, 0.0238, 0.0440],
        "thrust_n_per_unit": 27.8,
        "torque_nm_per_unit": [5.5, 5.5, 0.72],
        "thrust_limit": 0.89,
        "torque_limit": [0.06, 0.06, 0.035],
        "thrust_rate_per_s": 1.6,
        "torque_rate_per_s": [3.0, 3.0, 1.0],
        "position": {
            "rho_0": [3.0, 3.0, 3.0],
            "rho_inf": [0.22, 0.22, 0.22],
            "l": [0.40, 0.40, 0.40],
            "preset_c": [5.0, 5.0, 5.0],
            "lambda": [1.8, 1.8, 3.0],
            "gain": [1.4, 1.4, 3.0],
        },
        "attitude": {
            "rho_0": [0.4, 0.4, 0.4],
            "rho_inf": [0.10, 0.10, 0.10],
            "l": [0.50, 0.50, 0.50],
            "preset_c": [5.0, 5.0, 5.0],
            "lambda": [6.0, 6.0, 4.0],
            "gain": [7.0, 7.0, 5.0],
        },
    }


def _hover_trace_row(mode=3, sent=True):
    mass = 2.0643
    g = 9.80665
    force_z = mass * g
    raw_collective = force_z / 27.8
    cand_collective = min(raw_collective, 1.6 * 0.001)
    return Row(
        timestamp=1_000_000,
        timestamp_sample=1_000_000,
        mode=mode,
        candidate_valid=True,
        sent=sent,
        dt_s=0.001,
        elapsed_s=0.0,
        position_sample=1_000_000,
        attitude_sample=1_000_000,
        position_ned_m=[0.0, 0.0, -1.0],
        velocity_ned_m_s=[0.0, 0.0, 0.0],
        attitude_wxyz=[1.0, 0.0, 0.0, 0.0],
        angular_velocity_frd_rad_s=[0.0, 0.0, 0.0],
        reference_timestamp=1_000_000,
        reference_position_ned_m=[0.0, 0.0, -1.0],
        reference_velocity_ned_m_s=[0.0, 0.0, 0.0],
        reference_acceleration_ned_m_s2=[0.0, 0.0, 0.0],
        reference_yaw_ned_rad=0.0,
        reference_yawspeed_ned_rad_s=0.0,
        position_eso_status=1,
        position_eso_valid=True,
        position_eso_integrated=True,
        position_orientation_sample=1_000_000,
        position_input_first=990_000,
        position_input_last=1_000_000,
        position_eso_dt_s=0.01,
        position_eso_h_ned_m_s=[0.0, 0.0, 0.0],
        position_eso_innovation_ned_m_s=[0.0, 0.0, 0.0],
        position_disturbance_ned_m_s2=[0.0, 0.0, 0.0],
        attitude_eso_status=1,
        attitude_eso_valid=True,
        attitude_eso_integrated=True,
        attitude_input_first=990_000,
        attitude_input_last=1_000_000,
        attitude_eso_dt_s=0.01,
        attitude_eso_h_frd_rad_s=[0.0, 0.0, 0.0],
        attitude_eso_innovation_frd_rad_s=[0.0, 0.0, 0.0],
        attitude_disturbance_frd_rad_s2=[0.0, 0.0, 0.0],
        position_error_ned_m=[0.0, 0.0, 0.0],
        velocity_error_ned_m_s=[0.0, 0.0, 0.0],
        position_envelope_m=[3.0, 3.0, 3.0],
        position_envelope_margin_m=[3.0, 3.0, 3.0],
        position_beta0_m=[0.0, 0.0, 0.0],
        position_beta_dot0_m_s=[0.0, 0.0, 0.0],
        position_beta_m=[0.0, 0.0, 0.0],
        position_beta_dot_m_s=[0.0, 0.0, 0.0],
        position_beta_ddot_m_s2=[0.0, 0.0, 0.0],
        position_sliding_ned_m_s=[0.0, 0.0, 0.0],
        desired_quaternion_wxyz=[1.0, 0.0, 0.0, 0.0],
        desired_omega_frd_rad_s=[0.0, 0.0, 0.0],
        desired_omega_dot_frd_rad_s2=[0.0, 0.0, 0.0],
        attitude_error_qv=[0.0, 0.0, 0.0],
        attitude_error_qv_dot_per_s=[0.0, 0.0, 0.0],
        attitude_envelope=[0.4, 0.4, 0.4],
        attitude_envelope_margin=[0.4, 0.4, 0.4],
        attitude_beta0=[0.0, 0.0, 0.0],
        attitude_beta_dot0_per_s=[0.0, 0.0, 0.0],
        attitude_beta=[0.0, 0.0, 0.0],
        attitude_beta_dot_per_s=[0.0, 0.0, 0.0],
        attitude_beta_ddot_per_s2=[0.0, 0.0, 0.0],
        attitude_sliding_per_s=[0.0, 0.0, 0.0],
        force_ned_n=[0.0, 0.0, force_z],
        torque_frd_nm=[0.0, 0.0, 0.0],
        previous_wrench=[0.0, 0.0, 0.0, 0.0],
        raw_wrench=[0.0, 0.0, 0.0, raw_collective],
        candidate_wrench=[0.0, 0.0, 0.0, np.float32(cand_collective)],
        limit_flags=32,
        sustained_clip_flags=0,
        fault_flags=0,
        imu_valid=True,
        imu_sample=999_000,
        imu_integral_dt_us=4000,
        imu_clipping=0,
        imu_specific_force_frd_m_s2=[0.0, 0.0, -9.80665],
    )


def test_versioned_trace_reader_falls_back_to_v1_for_legacy_bags():
    legacy_row = Row(timestamp_sample=100, position_sliding_ned_m_s=[0, 0, 0])
    version, rows = read_trace_stream({"/eso/pregme/full_trace": [legacy_row]})
    assert version == "v1" and rows == [legacy_row]
    v2_row = _hover_trace_row()
    version2, rows2 = read_trace_stream(
        {"/eso/pregme/full_trace": [legacy_row], "/eso/pregme/full_trace_v2": [v2_row]}
    )
    assert version2 == "v2" and rows2 == [v2_row]


def test_full_trace_v2_reconstructs_equations_and_catches_drift():
    cfg = _sample_cfg()
    row = _hover_trace_row(mode=3, sent=True)
    summary = verify_full_trace_v2([row], cfg, expected_mode=3, sent_keys=[1_000_000])
    assert summary["valid_candidate_samples"] == 1
    assert summary["max_force_reconstruction_error_n"] < 1e-12

    shadow_ok = _hover_trace_row(mode=1, sent=False)
    shadow_invalid = _hover_trace_row(mode=1, sent=False)
    shadow_invalid.candidate_valid = False
    summary_shadow = verify_full_trace_v2([shadow_invalid, shadow_ok], cfg, expected_mode=1)
    assert summary_shadow["valid_candidate_samples"] == 1

    corrupted = _hover_trace_row(mode=1, sent=True)
    with pytest.raises(AssertionError):
        verify_full_trace_v2([corrupted], cfg, expected_mode=1)

    corrupted_force = _hover_trace_row(mode=3, sent=True)
    corrupted_force.force_ned_n = [0.0, 0.0, 10.0]
    with pytest.raises(AssertionError):
        verify_full_trace_v2([corrupted_force], cfg, expected_mode=3, sent_keys=[1_000_000])


def test_rehash_profile_roundtrip(tmp_path: Path):
    repo = Path(__file__).resolve().parents[2]
    target = tmp_path / "profile.yaml"
    target.write_text((repo / "config/sitl_x500.yaml").read_text(encoding="utf-8"), encoding="utf-8")
    sha, mark = rehash_profile_file(target, "sitl_x500_custom")
    loaded = yaml.safe_load(target.read_text(encoding="utf-8"))["pregme_control"]["ros__parameters"]
    assert compute_profile_hash(loaded) == (sha, mark)
    assert mark == f"FIXTURE:sitl_x500_custom:{sha[:12]}"
