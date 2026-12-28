"""One immutable plan per run directory. Only missing case records may resume."""
import argparse
import hashlib
import json
import os
import time
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .model import (Library,ROOT,ID,BASE,AMP,nominal,trim,excitation,vector,HERE,check,arr)
from .sampling import run_paths,sensors
from .plan import matrix,random_cases,SIZES,prepare
from .metrics import evaluate

CONTRACT=ROOT/'docs/m9_d3_experiment_contract.md'
OUTPUT=ROOT/'output/m9-d3'

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def encode(data):
    return json.dumps(data,default=lambda v:v.tolist(),sort_keys=True,ensure_ascii=False,allow_nan=False)

def atomic(path,data):
    tmp=path.with_suffix(f'.{os.getpid()}.{time.time_ns()}.tmp')
    with tmp.open('xb') as f:
        if path.suffix=='.npz':
            np.savez(f,**data)
        else:
            f.write(encode(data).encode())
    os.link(tmp,path)
    tmp.unlink()

def read(path):
    return json.loads(path.read_text())

def run_one(lib,s):
    p,h,c,ctrl,u,v=prepare(s)
    record=dict(spec=s,body=p,observer=h,sensor=c,initial_trim=ctrl,amplitudes=AMP,
                planned_s=24,completed=False,stage='parameters',reason=None,duration_s=0)
    try:
        record['trim']=trim(p)
        if v.min()!=v.max():
            record['trim_low']=trim(p,v.min())
        vector(h)
    except ValueError as ex:
        record['reason']=str(ex)
        record['stage']='power' if '悬停' in str(ex) else 'parameters'
        return record,None
    if s.get('side')=='fixed':
        base,rc=lib.plant(nominal(),excitation())
        check(not rc,'reference run failed')
        u[:,9:13]=base[:,13:17]
    z,rc=lib.plant(p,u,control=ctrl)
    n=len(z)
    record['duration_s']=n/100
    record['completed']=rc==0
    record['stage']='controller' if rc>0 else 'integration' if rc<0 else 'complete'
    record['reason']='position_or_tilt' if rc>0 else 'step_limit' if rc<0 else None
    u=u[:n]
    y=sensors(z[:,:13],z[:,13:17],c,s['seed'])
    d=run_paths(lib,h,y,c,s['seed'])
    d.update(plant=z,input=u,voltage=v[:n],external=np.c_[u[:,:3]/p['mass'],
             np.linalg.solve(p['J'],u[:,3:6].T).T])
    record['metrics']=evaluate(d,s,not rc)
    return record,d

def worker(s):
    name=s['name']
    folder=dest/s['section']
    path=folder/(name+'.json')
    raw=path.with_suffix('.npz')
    if path.exists():
        old=read(path)
        check(encode(old['spec'])==encode(s) and
              (digest(raw) if raw.exists() else None)==old['sha256'],'checkpoint mismatch')
        return old['stage']
    record,d=run_one(lib,s)
    if d is not None:
        if not raw.exists():
            atomic(raw,d)
        else:
            with np.load(raw) as saved:
                check(all(np.array_equal(saved[k],v,equal_nan=True) for k,v in d.items()),'orphan mismatch')
    record['sha256']=digest(raw) if raw.exists() else None
    atomic(path,record)
    return record['stage']

def main():
    global dest,lib
    from collections import Counter
    ap=argparse.ArgumentParser()
    ap.add_argument('library',type=Path)
    ap.add_argument('folder',type=Path)
    ap.add_argument('stage',choices=['standard',*SIZES])
    ap.add_argument('--resume',action='store_true')
    ap.add_argument('--workers',type=int,default=10)
    args=ap.parse_args()
    dest=args.folder.resolve()
    check(OUTPUT.resolve() in dest.parents,'仅 D3 输出')
    verify=(OUTPUT/'baseline/contract.sha256').read_text().split()[0]
    check(digest(CONTRACT)==verify,'合同变更')
    specs=list(matrix() if args.stage=='standard' else random_cases(args.stage))
    check(len({(s['section'],s['name']) for s in specs})==len(specs),'duplicate case')
    source=[HERE/f for f in ['sampling.py','model.py','metrics.py','plan.py','run.py']]
    plan=dict(identity=ID,stage=args.stage,contract=verify,library=digest(args.library),
              sources={f.name:digest(f) for f in source},cases=specs)
    if args.stage in ('formal','review'):
        lock=dest.parent/'freeze.json'
        freeze=read(lock)
        check(all(plan[k]==freeze[k] for k in ('contract','library','sources')) and
              freeze[args.stage]==SIZES[args.stage][1],'正式方案未锁定')
        plan['freeze']=digest(lock)
    if args.resume:
        check(encode(plan)==encode(read(dest/'plan.json')),'plan mismatch')
    else:
        dest.mkdir(parents=True)
        atomic(dest/'plan.json',plan)
    for section in {s['section'] for s in specs}:
        (dest/section).mkdir(exist_ok=True)
    lib=Library(args.library)
    start=time.monotonic()
    with ProcessPoolExecutor(args.workers) as pool:
        counts=Counter(pool.map(worker,specs,chunksize=2))
    result=dict(stage=args.stage,n=len(specs),counts=counts,seconds=time.monotonic()-start)
    if not (dest/'finished.json').exists():
        atomic(dest/'finished.json',result)
    print(result)

if __name__=='__main__':
    main()
