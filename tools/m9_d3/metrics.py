"""Truth is joined here, by measurement generation tick, after observation."""
from collections import Counter
import numpy as np
from .model import TIME, B
from .sampling import ORIGIN

WINDOWS=dict(total=(4,24),initial=(0,.1),warm=(.1,4),level=(4,6),dynamic=(6,16),
             steady=(13,16),unload=(16,18),recovery=(18,24),remaining=(21,24))
LABELS=('mae','rmse','peak','bias','p50','p95','p99')
REASONS=['none','stream_expired','held_expired','source_age','regression','alignment','dt','history_budget']
CHANNELS=('NED','FRD')

def rms(a):
    return float(np.sqrt(np.mean(np.sum(a*a,axis=1)))) if len(a) else None

def dist(a):
    if not len(a):
        return {'n':0,'reason':'no_integrated_samples'}
    mag=np.linalg.norm(a,axis=1)
    ab=np.c_[abs(a),mag]
    mean=a.mean(axis=0)
    return dict(n=len(a),**dict(zip(LABELS,[ab.mean(axis=0),np.sqrt(np.mean(ab**2,axis=0)),
                ab.max(axis=0),np.r_[mean,np.linalg.norm(mean)],*np.percentile(ab,[50,95,99],axis=0)])))

def data(d,ch):
    e,r=d['event'],d['response']
    i=np.flatnonzero((e[:,3]==3+ch)&(r[:,0]==3))
    k=d['tick'][i]
    ext=d['external'][k,ch*3:ch*3+3]
    eq=d['plant'][k,43+ch*3:46+ch*3]-r[i,4:7]
    return i,k,r[i,10:13],ext,eq

def outages(grid,hz):
    edges=np.flatnonzero(np.diff(np.r_[0,~grid,0]))
    pairs=edges.reshape(-1,2)
    duration=(pairs[:,1]-pairs[:,0])/hz
    return dict(longest_invalid_s=max(duration,default=0.),invalid_s=duration.sum(),
                outages_s=pairs/hz,unrecovered=bool(len(grid) and not grid[-1]))

def evaluate(d,s,done):
    z=d['plant']
    raw=z[:,17:21]
    residual=(np.clip(raw,0,1)-raw)@np.linalg.inv(B).T
    e,r=d['event'],d['response']
    resets=np.flatnonzero(r[:,1])
    res=dict(saturation=np.mean(np.any((raw<0)|(raw>1),axis=1)),
             min_margin=np.min(np.minimum(raw,1-raw),axis=0),
             max_allocation_residual=np.max(abs(residual),axis=0),
             norm_error=max(z[:,49]),max_position=max(np.linalg.norm(z[:,:3],axis=1)),
             reset=len(resets),reasons=dict(Counter(REASONS[int(i)] for i in r[resets,1])),
             decisions=dict(Counter(str(int(i)) for i in r[:,0])))
    windows=dict(WINDOWS)
    if s['kind']=='pulse':
        windows.update(pulse=(6,7),pulse_unload=(7,9))
    for ch,name in enumerate(CHANNELS):
        i,k,hat,ext,eq=data(d,ch)
        t=TIME[k]
        valid=np.zeros(len(z[::1 if ch else 2]),bool)
        valid[k//(1 if ch else 2)]=True
        u=r[i,2].astype(int)
        age=(e[i,0]-e[u,1])/1000
        pair=(e[i,1]-e[u,1])/1000
        invalid=(age>150)|(pair<0)|(pair>60)|(e[u,0]>e[i,0])
        ix=r[i,13].astype(int)
        held=r[ix,2].astype(int)
        invalid|=(ix<0)|(e[i,0]-e[held,1]>150000)|(e[i,0]-e[ix,1]>150000)
        if ch==0:
            rot=r[i,3].astype(int)
            invalid|=(e[rot,1]>e[i,1])|(e[i,1]-e[rot,1]>60000)|(e[i,0]-e[rot,1]>150000)
            invalid|=e[i,0]-e[r[ix,3].astype(int),1]>150000
        if invalid.any():
            raise RuntimeError('invalid sample entered integration')
        recovery=np.searchsorted(e[i,0],e[resets,0],side='right')
        rt=[(e[i[j],0]-e[a,0])/1e6 if j<len(i) else None for j,a in zip(recovery,resets)]
        stats=dict(expected=len(valid),integrated=len(i),rate=valid.mean(),
                   wrong_pair_rate=invalid.mean() if len(i) else None,
                   age_ms=np.percentile(age,[50,95,99,100]) if len(i) else None,
                   gap_ms=np.percentile(pair,[50,95,99,100]) if len(i) else None,
                   reset_recovery_s=rt,**outages(valid,100 if ch else 50))
        if not len(i):
            stats['reason']='no_integrated_samples'
        for key,(lo,hi) in windows.items():
            mask=(t>=lo)&(t<hi)
            stats[key]=dict(external=dist((hat-ext)[mask]),equivalent=dist((hat-eq)[mask]))
        mask=(t>=4)
        stats['estimate']=dist(hat[mask])
        stats['false']=dist(hat[mask&np.all(ext==0,axis=1)])
        stats['model_gap']=dist((eq-ext)[mask])
        stats['A_external']=dist((d['direct'][k,ch,6:9]-ext)[mask])
        stats['A_equivalent']=dist((d['direct'][k,ch,6:9]-eq
                                   +d['direct'][k,ch,:3]-r[i,4:7])[mask])
        stats['network_delta']=dist((hat-d['direct'][k,ch,6:9])[mask])
        stats['rebuild']=dist((hat-eq)[r[ix,0]==2])
        res[name]=stats
    errors=[res[ch]['total']['equivalent'].get('rmse',[None])[-1] for ch in CHANNELS]
    res['over']=None if not done or None in errors else bool(errors[0]>.1 or errors[1]>.01)
    return res
