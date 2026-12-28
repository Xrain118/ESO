"""Independent reduction from plant states, event payloads and selected timestamps."""
import csv
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from tools.calibration import dynamics
from tools.calibration.replay import JKEY

def load(f):
    return json.loads(f.read_text())

def sha(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()

def terminal(d,r):
    # Repeat the final held 10 ms on the pre-existing Python body implementation.
    p=r['body']
    b=dynamics.Body({'mass_kg':p['mass'],JKEY:np.ravel(p['J'])})
    x=d['plant'][-1,:13]
    wrench=d['plant'][-1,37:43]
    ext=d['input'][-1,:6]
    assert all(v==0 for v in p['rise']+p['fall']) and p['delay']%10==0
    for sub in range(1,11):
        x,k=b.advance(x,.001,np.tile(wrench,(3,1)),ext[:3],ext[3:])
        for name,value,limit in [
            ('speed_m_s',np.linalg.norm(x[3:6]),200),
            ('angular_rad_s',np.linalg.norm(x[10:]),150),
            ('position_m',np.linalg.norm(x[:3]),5 if p['mode']==1 else np.inf),
            ('tilt_deg',np.degrees(np.arccos(np.clip(1-2*x[7:9]@x[7:9],-1,1))),60 if p['mode']==1 else np.inf)]:
            if value>limit:
                return dict(name=r['spec']['name'],stop=name,limit=limit,value=value,
                            time_s=(len(d['plant'])-1)*.01+sub*.001)
    raise AssertionError('unexplained termination')

def audit(task):
    stage,path,spec=task
    rec=load(path)
    assert rec['spec']==spec and spec['identity']=='synthetic_test_only'
    result=dict(stage=stage,name=path.stem,group=spec.get('group'),status=rec['stage'])
    raw=path.with_suffix('.npz')
    if rec['stage']=='parameters':
        assert rec['reason'] and not raw.exists()
        eigs=[np.linalg.eigvalsh(np.reshape(v,(3,3))) for v in (rec['body']['J'],rec['observer'][JKEY])]
        assert any(j[2]>j[0]+j[1] for j in eigs)
        return result
    assert sha(raw)==rec['sha256']
    with np.load(raw) as saved:
        d=dict(saved)
    z=d['plant']
    m=rec['metrics']
    if not rec['completed']:
        result['end']=terminal(d,rec)
    else:
        assert len(z)==2400
    p=rec['body']
    cmd=d['input']
    ev=d['event']
    r=d['response']
    assert np.isfinite(z).all() and z[:,49].max()<=1e-5
    assert abs(np.linalg.norm(z[:,6:10],axis=1)-1).max()<1e-12
    assert np.all((z[:,29:33]>=0)&(z[:,29:33]<=1))
    assert np.array_equal(ev[:,2],100000000+10000*d['tick'])
    assert np.all(np.diff(ev[:,0])>=0)
    assert (r[:,1]!=0).sum()==m['reset']
    assert abs((np.any((z[:,17:21]<0)|(z[:,17:21]>1),axis=1)).mean()-m['saturation'])<1e-12
    w=z[:,10:13]
    moment=z[:,40:43]+cmd[:,3:6]-np.cross(w,w@p['J'])
    assert np.max(abs(moment-z[:,46:49]@p['J']))<1e-9
    quat=z[:,6:10]
    a,b,c,l=quat.T
    down=np.c_[2*(b*l+a*c),2*(c*l-a*b),1-2*(b*b+c*c)]
    accel=(cmd[:,:3]+down*z[:,39,None])/p['mass']+[0,0,9.80665]
    assert np.max(abs(accel-z[:,43:46]))<1e-9
    assert np.allclose(d['external'][:,:3]*p['mass'],cmd[:,:3],atol=1e-12,rtol=0)
    assert np.allclose(d['external'][:,3:]@p['J'],cmd[:,3:6],atol=1e-12,rtol=0)
    result['integrations']=0
    result['reset']=m['reset']
    for ch,label in enumerate(('NED','FRD')):
        ix=np.flatnonzero((ev[:,3]==3+ch)&(r[:,0]==3))
        v=m[label]
        assert len(ix)==v['integrated'] and v['expected']==len(z[::1 if ch else 2])
        result['integrations']+=len(ix)
        prev=r[ix,13].astype(int)
        assert ((prev>=0)&(prev<ix)).all()
        assert np.all((ev[ix,1]-ev[prev,1]>=2000)&(ev[ix,1]-ev[prev,1]<=50000))
        for t in (ix,prev):
            assert np.all((ev[t,1]<=ev[t,2])&(ev[t,2]<=ev[t,0])&(ev[ix,0]-ev[t,1]<=150000))
            for col in ([2] if ch else [2,3]):
                q=r[t,col].astype(int)
                assert np.all((q>=0)&(q<t)&(r[q,0]==1)&(ev[q,1]<=ev[t,1])&
                              (ev[t,1]-ev[q,1]<=60000)&(ev[ix,0]-ev[q,1]<=150000))
        k=d['tick'][ix]
        ext=d['external'][k,ch*3:ch*3+3]
        eq=z[k,43+ch*3:46+ch*3]-r[ix,4:7]
        for target,truth in [('external',ext),('equivalent',eq)]:
            for win,lo,hi in [('total',400,2400),('steady',1300,1600)]:
                err=(r[ix,10:13]-truth)[(k>=lo)&(k<hi)]
                stats=v[win][target]
                assert len(err)==stats['n']
                if len(err):
                    val=np.linalg.norm(err)/np.sqrt(len(err))
                    assert abs(stats['rmse'][-1]-val)<1e-10
                    assert abs(stats['p95'][-1]-np.quantile(np.linalg.norm(err,axis=1),.95))<1e-10
                    result[f'{label}_{target}_{win}']=val
                else:
                    assert stats['reason']
        result[label+'_rate']=len(ix)/v['expected']
    return result

def run(folder,analysis,out):
    out.mkdir()
    jobs=[]
    for stage in ['smoke','pilot','standard','formal','review']:
        root=folder/stage
        plan=load(root/'plan.json')
        assert len(plan['cases'])==len(list(root.glob('*/*.json')))==load(root/'finished.json')['n']
        for s in plan['cases']:
            jobs.append((stage,root/s['section']/(s['name']+'.json'),s))
    with ProcessPoolExecutor(10) as pool:
        rows=list(pool.map(audit,jobs,chunksize=5))
    with (analysis/'groups.csv').open(encoding='utf-8-sig') as f:
        groups=list(csv.DictReader(f))
    assert len(groups)==10
    for g in groups:
        sample=[r for r in rows if r['stage']==g['stage'] and r['group']==g['group']]
        good=[r for r in sample if r['status']=='complete']
        assert len(sample)==int(g['n']) and len(good)==int(g['complete'])
        assert sum(x['reset'] for x in good)==int(g['resets'])
        assert sum(x['NED_equivalent_total']>.1 or x['FRD_equivalent_total']>.01 for x in good)==int(g['over'])
        for key,value in g.items():
            if key.endswith(('_p50','_p95')):
                vals=[v[key[:-4]] for v in good]
                assert abs(np.quantile(vals,float(key[-2:])/100)-float(value))<1e-10
    stops=[r['end'] for r in rows if 'end' in r]
    totals=dict(identity='synthetic_test_only',plans=len(jobs),runs=sum('integrations' in r for r in rows),
        verified_integrations=sum(r.get('integrations',0) for r in rows),group_rows=len(groups),
        terminal_checks=stops)
    (out/'independent.json').write_text(json.dumps(totals,indent=2))
    print({k:v for k,v in totals.items() if k!='terminal_checks'},len(stops))

if __name__=='__main__':
    run(*map(Path,sys.argv[1:]))
