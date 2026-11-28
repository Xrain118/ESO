import json,sys
from pathlib import Path
import yaml
repo=next(p for p in Path(__file__).resolve().parents if (p/'tools/analyze_x500_t13.py').is_file())
sys.path.insert(0,str(repo/'tools'))
from analyze_x500_t12 import read_bag
from analyze_full_trace import verify_full_trace_v2
from profile_hash import compute_profile_hash
base=Path(sys.argv[1])
results={}
for name in ('hover','yaw'):
    case=base/('hover_'+name)/name
    if not (case/'replay.json').is_file(): continue
    cfg=yaml.safe_load((case/'profile.yaml').read_text())['pregme_control']['ros__parameters']
    expected=compute_profile_hash(cfg)
    assert expected==(cfg['fixture']['parameter_set_sha256'],cfg['fixture']['watermark'])
    d=read_bag(next((case/'dds').glob('*.db3')))
    sent=[m.timestamp_sample for m in d['/fmu/in/vehicle_thrust_setpoint']]
    results[name]=verify_full_trace_v2(d['/eso/pregme/full_trace_v2'],cfg['full_control'],expected_mode=3,sent_keys=sent)
    print(name,results[name],flush=True)
Path(sys.argv[2]).write_text(json.dumps(results,indent=2)+'\n')
