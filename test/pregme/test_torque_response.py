"""The external-load check must survive feedback cancellation, but reject bad loads."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from analyze_torque_response import edge_slope, integrated_rate, physical_load_verified


def test_motor_feedback_can_cancel_the_raw_step_without_hiding_external_load():
    # Exact opposing feedback makes the old net-rate criterion fail even though
    # the applied external acceleration is one. Independent motor subtraction
    # must recover it using the very same 15–90 ms windows and truth samples.
    time = np.arange(-200000., 204000., 4000.)
    truth_time = np.arange(-180000., 200000., 20000.)
    external = np.zeros((len(time), 3))
    external[time >= 0, 0] = 1
    motor = -external
    net_rate = integrated_rate(time, external + motor, truth_time)
    motor_rate = integrated_rate(time, motor, truth_time)
    raw = edge_slope(truth_time, net_rate, 0)[0]
    residual = edge_slope(truth_time, net_rate - motor_rate, 0)[0]
    assert raw == pytest.approx(0)
    assert residual == pytest.approx(1)
    assert physical_load_verified([1, 0, 0], [1, 0, 0], residual, residual - 1)


@pytest.mark.parametrize('actual,residual,balance', [
    ([0, 0, 0], 1., 0.),  # no actual load, even if rate noise looks plausible
    ([-1, 0, 0], 1., 0.),  # reversed injection
    ([.5, 0, 0], 1., 0.),  # wrong amplitude
    ([1, 0, 0], 0., 0.),  # wrench recorded but no matching dynamic response
    ([1, 0, 0], 1., .3),  # unexplained dynamics / bad alignment
    ([1, 0, 0], float('nan'), 0.),
])
def test_physics_check_rejects_missing_or_inconsistent_evidence(actual, residual, balance):
    assert not physical_load_verified(actual, [1, 0, 0], residual, balance)


def test_missing_samples_and_physics_coverage_fail_closed():
    with pytest.raises(ValueError, match='Insufficient'):
        edge_slope([0, 20000], np.zeros((2, 3)), 0)
    with pytest.raises(ValueError, match='increase strictly'):
        integrated_rate([0, 0], np.zeros((2, 3)), [0])
    with pytest.raises(ValueError, match='does not cover'):
        integrated_rate([0, 4000], np.zeros((2, 3)), [8000])


def test_archived_runtime_rejects_a_live_build_symlink(tmp_path):
    from record_x500_t13 import archived_runtime
    (tmp_path / 'px4').write_bytes(b'firmware')
    target = tmp_path / 'live_build'
    target.write_bytes(b'node')
    (tmp_path / 'pregme_control_node').symlink_to(target)
    with pytest.raises(ValueError, match='not symlinks'):
        archived_runtime(tmp_path)
