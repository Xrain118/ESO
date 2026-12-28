"""Additional trace-level tests and reproducibility checks. Run after the matrix."""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .model import (B,M,J,G,E,AUDIT,BASE,AMP,Library,POS,SPIN,full,trim,nominal,
                    power,allocation,TIME)
from .metrics import data
from .run import run_one,read,encode,digest
from .plan import random_cases
from .analyze import loadraw,write

def validate(lib,folder,out):
    out.mkdir()
    root=folder/'standard'
    def test(section,name):
        path=root/section/(name+'.json')
        return read(path),loadraw(path)
    for stage in ('smoke','pilot','formal','review'):
        specs=list(random_cases(stage))
        assert encode(specs)==encode(read(folder/stage/'plan.json')['cases'])
        for s in specs[:5]:
            r,d=run_one(lib,s)
            path=folder/stage/'monte_carlo'/(s['name']+'.json')
            old=read(path)
            assert old.pop('sha256')==digest(path.with_suffix('.npz')) and encode(old)==encode(r)
            with np.load(path.with_suffix('.npz')) as saved:
                for k in d:
                    assert np.array_equal(d[k],saved[k],equal_nan=True)
    print('20 independent same-seed reruns identical')
    a=np.array(AUDIT['axis'])
    c=np.array(AUDIT['ct'])
    weak=allocation.effectiveness(AUDIT['pos'],a,c,np.array([1,1,-1,-1])*.049/c)[1]
    assert weak[2] and not np.all(weak)
    assert np.all(np.diag(E[[0,1,2,5]]@B)*[1,1,1,-1]>0)
    for cg in (np.zeros(3),np.array([.01,-.003,.002])):
        for v in (14,15,16):
            p=dict(nominal(),cg=cg,voltage=v)
            op=trim(p)
            cmd=np.r_[op['trim'],op['h']]
            def wrench(u):
                x=power.inverse(B@u,0)
                f=.2+(full(v)-.2)*power.relative(x,.4)
                forces=np.c_[np.zeros((4,2)),-f]
                return np.r_[np.cross(POS-cg,forces).sum(axis=0)+[0,0,.018*f@SPIN],sum(f)]
            assert np.max(abs(wrench(cmd)-[0,0,0,M*G]))<1e-9
            derivative=np.array([(wrench(cmd+x)-wrench(cmd-x))/2e-5 for x in 1e-5*np.eye(4)]).T
            assert np.max(abs(op['jacobian']-derivative))<1e-9
            if cg[0]:
                assert abs(derivative[1,3])>.01
    print('weak rows, signs, offset balance, local slopes OK')
    for name in ('order','rollback','old','future','duplicate','burst','input100'):
        r,d=test('timing',name)
        m=r['metrics']
        assert m['reset']>0
        res=d['response']
        if name=='input100':
            assert not (res[:,0]==3).any() and m['over'] is None
            assert all(m[ch]['total']['equivalent']['reason']=='no_integrated_samples' for ch in ('NED','FRD'))
        else:
            for stream in [3,4]:
                ix=np.flatnonzero((d['event'][:,3]==stream)&(res[:,0]>=2))
                assert res[ix[-1],0]==3
                for restart in np.flatnonzero(res[:,1]):
                    nxt=ix[ix>=restart][0]
                    assert res[nxt,0]==2 and res[nxt,13]==-1
        if name=='duplicate':
            assert (res[:,0]==-1).sum()==20 and 'stream_expired' in m['reasons']
    print('anomaly gates and reinitialization OK')
    f=list((folder/'figures').glob('*.svg'))
    assert len(f)==18
    for path in f:
        ET.parse(path)
        assert 'synthetic_test_only' in path.read_text()
    print('18 SVGs valid')
    ref,raw=test('deterministic','reference')
    for ch,label in enumerate(('NED','FRD')):
        i,k,h,x,q=data(raw,ch)
        total=(k>=400)
        energy=np.sum((h-q)**2,axis=1)
        for a,b in [(600,800),(1600,1800)]:
            print(label,a/100,b/100,'SSE fraction',energy[(k>=a)&(k<b)].sum()/energy[total].sum())
    for section,name in [('deterministic','reference'),('disturbance','step2p'),('timing','burst'),
                         ('timing','physical20'),('propulsion','sag')]:
        rec,d=test(section,name)
        r,e=d['response'],d['event']
        lines=[]
        for ch,label in enumerate(('NED','FRD')):
            i,k,h,x,q=data(d,ch)
            for j,idx in enumerate(i):
                u,orient,prev=r[idx,[2,3,13]].astype(int)
                fields=dict(frame=label,t_s=k[j]/100,source_us=e[idx,1],receipt_us=e[idx,0],
                    input_us=e[u,1],q_us=e[orient,1] if orient>=0 else None,
                    held_input_us=e[int(r[prev,2]),1],held_measurement_us=e[prev,1])
                for key,vec in [('external',x[j]),('equivalent',q[j]),('estimate',h[j]),
                                ('known',r[idx,4:7]),('innovation',r[idx,7:10]),('held_known',r[prev,4:7])]:
                    fields.update({key+'_'+a:v for a,v in zip('xyz',vec)})
                lines.append(fields)
        write(out/(name+'.csv'),lines)

if __name__=='__main__':
    validate(Library(sys.argv[1]),*map(Path,sys.argv[2:]))
