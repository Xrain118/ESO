"""Record the decision after smoke and pilot, before formal generation."""
import sys
import time
from pathlib import Path
from collections import Counter
from .run import read,atomic,digest,check,OUTPUT
from .plan import SIZES

def lock(folder):
    check(OUTPUT.resolve() in folder.resolve().parents,'path')
    info={}
    for stage in ('smoke','pilot'):
        root=folder/stage
        plan=read(root/'plan.json')
        run=read(root/'finished.json')
        check(run['n']==SIZES[stage][1] and run['stage']==stage,'incomplete')
        groups=Counter()
        size=0
        for s in plan['cases']:
            path=root/'monte_carlo'/(s['name']+'.json')
            record=read(path)
            check(record['spec']==s and record['completed'] and record['sha256']==digest(path.with_suffix('.npz')),'pilot needs review')
            size+=path.with_suffix('.npz').stat().st_size
            groups[s['group']]+=1
        for k in ('contract','library','sources'):
            check(info.setdefault(k,plan[k])==plan[k],'changed')
        info[stage]=dict(run,groups=groups,bytes=size,plan=digest(root/'plan.json'))
    atomic(folder/'freeze.json',dict(info,formal=1000,review=200,at=time.time(),
          policy='v1 unchanged; synthetic_test_only, 200+40 per group; no performance selection',
          estimated_raw_bytes=12*info['pilot']['bytes']))

if __name__=='__main__':
    lock(Path(sys.argv[1]))
