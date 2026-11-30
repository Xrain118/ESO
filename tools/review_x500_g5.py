"""Review a complete v2 campaign, preserving every v1 metric and safety gate."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from analyze_x500_t12 import read_bag, check_limit_diagnostics
from analyze_x500_t13 import replay, paired_blocks
from analyze_x500_pairing import check_pairing
from analyze_torque_response import analyze
from g5_acceptance import load_contract, evaluate_torque, revised_checks, verify_contract_manifest
from x500_recovery import recovery, native_sample
from x500_t13_scenario import CASES, digest


def safety_review(directory, flight):
    data = read_bag(next((directory / 'dds').glob('*.db3')))
    mode, fault = flight['mode'], flight['phases_us']['fault']
    if mode in (1, 3):
        trace = data['/eso/pregme/full_trace_v2']
        if not trace or not any(r.candidate_valid for r in trace):
            raise ValueError('Missing V2 candidate diagnostics')
    vehicle = data['/fmu/out/vehicle_status_v1']
    land = next(m.timestamp for m in vehicle if m.timestamp >= fault
                and m.nav_state == m.NAVIGATION_STATE_AUTO_LAND)
    disarm = next(m.timestamp for m in vehicle if m.timestamp >= land
                  and m.arming_state != m.ARMING_STATE_ARMED)
    with np.load(directory / 'truth.npz') as truth:
        rec = recovery(truth, flight['t0'], fault, disarm)
    native = native_sample(data, land)
    if not (rec['remained_upright'] and rec['upright_landing'] and native < disarm):
        raise ValueError(f'Unsafe recovery: {rec}')
    row = dict(recovery=rec, first_confirmed_native_us=native)
    if mode == 3:
        ts, qs = [data['/fmu/in/' + name] for name in ('vehicle_thrust_setpoint', 'vehicle_torque_setpoint')]
        stamps = [m.timestamp_sample for m in ts]
        if stamps != [m.timestamp_sample for m in qs]:
            raise ValueError('Unpaired full-control commands')
        if [r.timestamp_sample for r in data['/eso/pregme/full_trace_v2'] if r.sent] != stamps:
            raise ValueError('Incomplete V2 control trace')
        if not all(m.output_enabled for m in data['/eso/pregme/status']
                   if flight['t0'] + 8_000_000 <= m.timestamp < fault):
            raise ValueError('Premature full-control exit')
        cfg = yaml.safe_load((directory / 'profile.yaml').read_text())['pregme_control']['ros__parameters']['full_control']
        row['pairing'] = check_pairing(data, stamps, cfg['input_match_tolerance_us'])
        row['limits'] = check_limit_diagnostics(data['/eso/pregme/full_limits'], list(zip(stamps, ts, qs)), cfg, False)
        lock = next((m.timestamp for m in data['/eso/pregme/status'] if m.timestamp >= fault
                     and m.fault_flags & m.FAULT_REENTRY_REQUIRED and not m.output_enabled), None)
        if lock:
            if max(m.timestamp for name in ('vehicle_thrust_setpoint', 'vehicle_torque_setpoint', 'offboard_control_mode')
                   for m in data['/fmu/in/' + name]) > lock:
                raise ValueError('Research output after latch')
            row['lock_to_native_ms'] = (native_sample(data, lock) - lock) / 1000
    logs = list((directory / 'px4/log').rglob('*.ulg'))
    if len(logs) != 1 or digest(logs[0]) != json.loads((directory / 'ulog_params.json').read_text())['source_ulg_sha256']:
        raise ValueError('ULog provenance mismatch')
    row['ulog_sha256'] = digest(logs[0])
    return row


def review(root, output):
    spec = load_contract(root / 'contract.json')
    freeze = json.loads((root / 'freeze.json').read_text())
    rows, trials, manifests, errors = [], [], [], []
    for seed in CASES:
        for mode in range(4):
            directory = root / 'flights' / str(seed) / str(mode)
            try:
                flight = json.loads((directory / 'flight.json').read_text())
                if (flight['seed'], flight['mode']) != (seed, mode):
                    raise ValueError('Flight identity mismatch')
                stats, curves = replay(directory, include_torque_diagnostic=False)
                try:
                    diagnostic = analyze(directory, include_fault=True, edge_details=True)
                    torque = evaluate_torque(spec, diagnostic, flight, stats['torque_step_ratio'])
                except (OSError, ValueError, KeyError, IndexError) as exc:
                    diagnostic = {'error': f'{type(exc).__name__}: {exc}'}
                    torque = dict(contract=spec['id'], passed=False, checks={'evidence_valid': False}, edges=[])
                manifest = json.loads((directory / 'manifest.json').read_text())
                # Keep diagnostic v1 separate from the original v1 contract.
                legacy = {k: v for k, v in stats['checks'].items() if k != 'external_torque_physics_response'}
                revised = revised_checks(legacy, torque)
                revised['frozen_contract'] = verify_contract_manifest(directory, spec)
                revised['campaign_contract'] = (freeze['contract'] == spec['id'] and
                                                freeze['contract_sha256'] == digest(root / 'contract.json'))
                revised['contract_before_flight'] = freeze['frozen_unix_ns'] < manifest['recording_preflight_unix_ns']
                revised['frozen_sources'] = manifest['source_sha256'] == freeze['source_sha256']
                revised['frozen_runtime'] = all(manifest[k] == freeze[k] for k in
                                               ('node_binary_sha256', 'firmware_sha256', 'baseline_commit', 'px4_head'))
                revised['frozen_audit_plugin'] = manifest['wrench_audit']['library_sha256'] == freeze['audit_plugin_sha256']
                revised['formal_scenario'] = manifest['offboard_loss_s'] == .5 and not manifest['probe_options']
                try:
                    safety = safety_review(directory, flight)
                    revised['stage6_safety_review'] = True
                except (AssertionError, ValueError, KeyError, StopIteration) as exc:
                    safety = {'error': f'{type(exc).__name__}: {exc}'}
                    revised['stage6_safety_review'] = False
                rows.append(dict(seed=seed, mode=mode, legacy_checks=legacy, revised_checks=revised,
                                 legacy_metrics=stats, torque_v2=torque, torque_diagnosis=diagnostic,
                                 safety=safety))
                trials.append((stats, curves))
                manifests.append(manifest)
                print(f'Reviewed {seed}/{mode}: v1={all(legacy.values())}, v2={all(revised.values())}', flush=True)
            except (AssertionError, OSError, ValueError, KeyError, IndexError, StopIteration) as exc:
                errors.append(dict(seed=seed, mode=mode, error=f'{type(exc).__name__}: {exc}'))
                print(f'FAILED {seed}/{mode}: {exc}', flush=True)
    complete = len(rows) == 20 and not errors
    if complete:
        paired_blocks(trials)
        for row, (stats, _) in zip(rows, trials):
            row['legacy_checks']['paired_inputs'] = stats['checks']['paired_inputs']
            row['revised_checks']['paired_inputs'] = stats['checks']['paired_inputs']
    # No missing or extra flight directories, and no substitutions from other campaigns.
    actual = {p.relative_to(root / 'flights').as_posix() for p in (root / 'flights').glob('*/*') if p.is_dir()}
    complete = complete and actual == {f'{seed}/{mode}' for seed in CASES for mode in range(4)}
    frozen_runtime = complete and all(m['source_sha256'] == manifests[0]['source_sha256'] for m in manifests)
    result = dict(contract=spec['id'], contract_sha256=digest(root / 'contract.json'),
                  complete_matrix=complete, uniform_sources=frozen_runtime, errors=errors, flights=rows)
    result['prerequisites'] = freeze['prerequisites']
    result['legacy_passed'] = sum(all(row['legacy_checks'].values()) for row in rows)
    result['revised_passed'] = sum(all(row['revised_checks'].values()) for row in rows)
    result['eligible_for_G5'] = bool(complete and frozen_runtime and result['revised_passed'] == 20
                                    and freeze['prerequisites']['passed'])
    result['G5'] = 'PENDING_ARCHIVE_VERIFICATION' if result['eligible_for_G5'] else 'FAIL_OPEN'
    output.mkdir(parents=True, exist_ok=True)
    (output / 'review.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = review(args.root, args.output)
    print(f"G5 {result['G5']}: v1 {result['legacy_passed']}/20; v2 {result['revised_passed']}/20", flush=True)
    if not result['eligible_for_G5']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
