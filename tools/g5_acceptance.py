"""Versioned G5 torque gate. Never rewrites or deletes the frozen v1 verdict."""
import json
from pathlib import Path

from x500_t13_scenario import digest

CONTRACT_PATH = Path(__file__).with_name('contracts') / 't13_torque_response_v2.json'
CONTRACT_SHA256 = 'dff56e744a275f2e860e4ed62763ba72519e491a8cefe3e270abb69dd3fcb3f4'


def load_contract(path=CONTRACT_PATH):
    path = Path(path)
    spec = json.loads(path.read_text())
    if digest(path) != CONTRACT_SHA256 or spec['window_s'] != [.015, .090]:
        raise ValueError('Unsupported or altered acceptance contract; publish a new version')
    return spec


def evaluate_torque(spec, diagnosis, flight, legacy_ratios):
    import numpy as np
    from analyze_torque_response import torque_events
    plan = torque_events(flight, include_fault=True)
    expected = [event[0] for event in plan]
    edges = diagnosis.get('edges', [])
    checks = dict(
        measured_physics=diagnosis.get('evidence') == 'measured_physics',
        unchanged_window=diagnosis.get('window_s') == spec['window_s'],
        complete_events=[r['event'] for r in edges] == expected and len(edges) == len(legacy_ratios),
    )
    rows = []
    atol = spec['torque_absolute_tolerance_nm']
    low, high = spec['external_residual_ratio_open']
    earliest, latest = spec['application_delay_us_closed']
    for i, row in enumerate(edges):
        try:
            before = np.asarray(row['actual_torque_before_enu'])
            after = np.asarray(row['actual_torque_after_enu'])
            per_edge = dict(
                absolute_wrench=(before.shape == after.shape == (3,)
                    and i < len(plan)
                    and np.allclose(before, plan[i][2], atol=atol, rtol=0)
                    and np.allclose(after, plan[i][3], atol=atol, rtol=0)),
                application_timing=earliest <= row['actual_step_delay_us'] <= latest,
                truth_coverage=(row['truth_rate_finite'] and row['truth_rate_monotonic']
                    and row['truth_rate_gap_max_us'] <= spec['maximum_truth_rate_gap_us']),
                external_response=low < row['external_residual_ratio'] < high,
                dynamic_balance=abs(row['unexplained_ratio']) < spec['projected_balance_error_abs_lt'],
                legacy_reproduced=(i < len(legacy_ratios) and
                    abs(row['frozen_raw_ratio'] - legacy_ratios[i]) < spec['raw_ratio_comparison_tolerance']),
            )
        except (KeyError, TypeError, ValueError):
            per_edge = {'required_evidence': False}
        rows.append(dict(event=row['event'], checks={k: bool(v) for k, v in per_edge.items()}))
    checks['all_edges'] = bool(rows) and all(all(r['checks'].values()) for r in rows)
    return dict(contract=spec['id'], checks=checks, edges=rows, passed=all(checks.values()))


def revised_checks(legacy_checks, torque_result):
    # This list is deliberately not a general exclusion filter. A failure in any
    # other original safety or performance check remains a failure under v2.
    revised = dict(legacy_checks)
    revised.pop('external_torque_response')
    revised['external_torque_response_v2'] = torque_result['passed']
    return revised


def verify_contract_manifest(directory, spec):
    directory = Path(directory)
    manifest = json.loads((directory / 'manifest.json').read_text())
    saved = directory / 'acceptance_contract.json'
    metadata = manifest.get('acceptance_contract', {})
    return bool(saved.is_file() and load_contract(saved) == spec
                and metadata == dict(id=spec['id'], sha256=digest(saved))
                and digest(saved) == digest(CONTRACT_PATH)
                and 'wrench_audit' in manifest)
