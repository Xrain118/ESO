"""Additional stage-6 review; keeps the historical T13 acceptance unchanged."""
import json,sys,hashlib
from pathlib import Path
import numpy as np
import yaml
repo=next(p for p in Path(__file__).resolve().parents if (p/'tools/analyze_x500_t13.py').is_file())
sys.path.insert(0,str(repo/'tools'))
from analyze_x500_t12 import read_bag, check_limit_diagnostics
from analyze_x500_t13 import replay
from analyze_x500_pairing import check_pairing
from x500_recovery import recovery,native_sample

root=Path(sys.argv[1])
results=[]
manifests=[]
stats=[]
for directory in sorted(root.glob('*/*')):
    if not (directory/'flight.json').exists(): continue
    f=json.loads((directory/'flight.json').read_text())
    s,_=replay(directory)
    stats.append(s)
    manifests.append(json.loads((directory/'manifest.json').read_text()))
    d=read_bag(next((directory/'dds').glob('*.db3')))
    if f['mode'] in (1,3):
        trace=d['/eso/pregme/full_trace_v2']
        assert trace and any(r.candidate_valid for r in trace),'Missing new V2 candidate diagnostics'
    fault=f['phases_us']['fault']
    land=next(m.timestamp for m in d['/fmu/out/vehicle_status_v1'] if m.timestamp>=fault and m.nav_state==m.NAVIGATION_STATE_AUTO_LAND)
    disarm=next(m.timestamp for m in d['/fmu/out/vehicle_status_v1'] if m.timestamp>=land and m.arming_state!=m.ARMING_STATE_ARMED)
    with np.load(directory/'truth.npz') as truth:
        rec=recovery(truth,f['t0'],fault,disarm)
    assert rec['remained_upright'] and rec['upright_landing'],rec
    native=native_sample(d,land)
    assert native<disarm
    row=dict(seed=f['seed'],mode=f['mode'],checks=s['checks'],recovery=rec,first_confirmed_native_us=native)
    if f['mode']==3:
        ts=d['/fmu/in/vehicle_thrust_setpoint']; qs=d['/fmu/in/vehicle_torque_setpoint']
        stamps=[m.timestamp_sample for m in ts]
        assert stamps==[m.timestamp_sample for m in qs]
        assert [r.timestamp_sample for r in d['/eso/pregme/full_trace_v2'] if r.sent]==stamps,'Incomplete V2 control trace'
        assert all(m.output_enabled for m in d['/eso/pregme/status']
                   if f['t0']+8_000_000<=m.timestamp<fault),'Premature full-control exit before the terminal fault'
        cfg=yaml.safe_load((directory/'profile.yaml').read_text())['pregme_control']['ros__parameters']['full_control']
        row['pairing']=check_pairing(d,stamps,cfg['input_match_tolerance_us'])
        row['limits']=check_limit_diagnostics(d['/eso/pregme/full_limits'],list(zip(stamps,ts,qs)),cfg,False)
        lock=next((m.timestamp for m in d['/eso/pregme/status'] if m.timestamp>=fault and m.fault_flags&m.FAULT_REENTRY_REQUIRED and not m.output_enabled),None)
        if lock:
            assert max(m.timestamp for name in ('vehicle_thrust_setpoint','vehicle_torque_setpoint','offboard_control_mode') for m in d['/fmu/in/'+name])<=lock
            row['lock_to_native_ms']=(native_sample(d,lock)-lock)/1000
    logs=list((directory/'px4/log').rglob('*.ulg'))
    assert len(logs)==1
    sha=hashlib.sha256(logs[0].read_bytes()).hexdigest()
    assert sha==json.loads((directory/'ulog_params.json').read_text())['source_ulg_sha256']
    row['ulog_sha256']=sha
    results.append(row)
    print(f"Audited {f['seed']}/{f['mode']}: peak {rec['peak_tilt_deg']:.3f} deg",flush=True)
expected={1303,1304} if len(results)==8 else set(range(1301,1306))
assert {(r['seed'],r['mode']) for r in results}=={(s,m) for s in expected for m in range(4)}
for field in ('node_binary_sha256','firmware_sha256','source_sha256','baseline_commit','px4_head'):
    assert all(m[field]==manifests[0][field] for m in manifests),field
for seed in expected:
    block=[s for s in stats if s['seed']==seed]
    anchor=block[0]
    for s in block:
        assert s['origin']==anchor['origin'] and s['hashes']==anchor['hashes']
        assert s['offboard_loss_s']==.5 and s['firmware']==anchor['firmware']
        assert np.max(abs(np.subtract(s['truth_initial'],anchor['truth_initial'])))<1e-4
Path(sys.argv[2]).write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
failed=[(s['seed'],s['mode'],k) for s in stats for k,v in s['checks'].items() if not v]
if failed:
    print('Original T13 checks failed:',failed,flush=True)
    raise SystemExit(1)
