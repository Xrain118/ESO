"""Version migration changes only the external-torque decision, never safety gates."""
import copy
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from analyze_torque_response import torque_events
from g5_acceptance import load_contract, evaluate_torque, revised_checks, CONTRACT_PATH


def example(fault='drop_position'):
    flight = dict(fault=fault, phases_us={**{f'load_{i}': i * 1000000 for i in range(4)}, 'fault': 9000000})
    rows = [dict(event=name, actual_torque_before_enu=before.tolist(), actual_torque_after_enu=after.tolist(),
                 actual_step_delay_us=0, truth_rate_finite=True, truth_rate_monotonic=True,
                 truth_rate_gap_max_us=20000, external_residual_ratio=1., unexplained_ratio=.02,
                 frozen_raw_ratio=0.) for name, stamp, before, after in torque_events(flight, True)]
    return flight, dict(evidence='measured_physics', window_s=[.015, .09], edges=rows)


def test_v2_accepts_verified_cancellation_and_preserves_the_old_failure():
    flight, diag = example()
    result = evaluate_torque(load_contract(), diag, flight, [0., 0.])
    old = dict(external_torque_response=False, tracking=True, upright_landing=True)
    assert result['passed']
    assert all(revised_checks(old, result).values())
    assert not old['external_torque_response']
    old['upright_landing'] = False
    assert not all(revised_checks(old, result).values())


@pytest.mark.parametrize('field,value', [
    ('actual_torque_after_enu', [0., 0., 0.]),
    ('actual_torque_before_enu', [.1, 0., 0.]),
    ('actual_step_delay_us', -4000), ('actual_step_delay_us', 16000),
    ('truth_rate_gap_max_us', 40000), ('truth_rate_finite', False), ('truth_rate_monotonic', False),
    ('external_residual_ratio', .1), ('external_residual_ratio', 2.5),
    ('external_residual_ratio', float('nan')), ('unexplained_ratio', .15),
    ('unexplained_ratio', float('nan')), ('frozen_raw_ratio', .2),
])
def test_v2_rejects_load_timing_dynamics_and_comparison_errors(field, value):
    flight, diag = example()
    diag['edges'][0][field] = value
    assert not evaluate_torque(load_contract(), diag, flight, [0., 0.])['passed']


def test_v2_requires_fault_torque_and_does_not_accept_model_estimates():
    flight, diag = example('yaw_authority')
    assert [r['event'] for r in diag['edges']] == ['load_2', 'load_3', 'fault']
    assert evaluate_torque(load_contract(), diag, flight, [0., 0., 0.])['passed']
    missing = copy.deepcopy(diag)
    missing['edges'].pop()
    assert not evaluate_torque(load_contract(), missing, flight, [0., 0., 0.])['passed']
    diag['evidence'] = 'command_motor_model_estimate_only'
    assert not evaluate_torque(load_contract(), diag, flight, [0., 0., 0.])['passed']


def test_v2_fails_on_missing_edge_details_or_changed_contract(tmp_path):
    flight, diag = example()
    del diag['edges'][0]['actual_step_delay_us']
    assert not evaluate_torque(load_contract(), diag, flight, [0., 0.])['passed']
    spec = json.loads(CONTRACT_PATH.read_text())
    spec['projected_balance_error_abs_lt'] = 2.
    changed = tmp_path / 'changed.json'
    changed.write_text(json.dumps(spec))
    with pytest.raises(ValueError, match='altered'):
        load_contract(changed)
