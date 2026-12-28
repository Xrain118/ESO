"""Causal virtual sensors, virtual arrival clock, path A and path B."""
import numpy as np
from .model import TIME,check

ORIGIN=100_000_000
M0=[[6.864,10.458,12.873,83.230],[3.173,5.167,9.232,45.845],
    [3.438,5.538,10.109,46.758],[9.816,14.346,16.515,83.128],
    [3.033,4.050,7.138,46.316]]

def sensors(state,command,c,seed):
    rng=np.random.default_rng(seed)
    n=len(state)
    t=TIME[:n]
    ix=np.maximum(0,np.arange(n)-c.get('filter',0)/10)
    k=ix.astype(int)
    obs=state[k]+(ix-k)[:,None]*(state[np.ceil(ix).astype(int)]-state[k])
    v=obs[:,3:6]+rng.normal(size=(n,3))*.02*c.get('velocity',0)
    w=obs[:,10:13]+rng.normal(size=(n,3))*.004*c.get('gyro',0)
    v[:,0]+=c.get('drift',0)*(.02+.002*t)
    w[:,1]+=c.get('bias',0)*.005
    w[:,2]+=c.get('vibration',0)*.02*np.sin(2*np.pi*23*t)
    q=obs[:,6:10]
    a=rng.normal(size=(n,3))*.0015*c.get('angle',0)
    vec=q[:,1:]
    q=np.c_[q[:,0]-(a*vec).sum(axis=1),vec+q[:,0:1]*a+np.cross(vec,a)]
    q/=np.linalg.norm(q,axis=1)[:,None]
    return np.column_stack((obs[:,:3],v,q,w,-command[:,3],command[:,:3])).astype('f').astype(float)

def schedule(y,c,seed):
    rng=np.random.default_rng([seed,71])
    n=len(y)
    payloads=[y[:,6:10],np.c_[np.zeros((n,2)),y[:,13]],y[:,14:17],
              y[:,3:6],y[:,10:13],np.zeros((n,3))]
    blocks=[]
    for s,payload in enumerate(payloads):
        k=np.arange(0,n,2 if s in (0,3,5) else 1)
        pub=ORIGIN+10000*k
        src=pub.copy()
        delay=np.zeros(len(k))
        if s!=5:
            delay+=c.get('common',0)+rng.random(len(k))*c.get('jitter',0)
            if s in (1,2):
                delay+=c.get('input',0)
                src-=int(c.get('skew',0)*1000)
            if c.get('m0'):
                delay+=np.interp(rng.random(len(k)),[0,.5,.95,.99,1],[0,*M0[s]])
        e=np.zeros((len(k),9))
        e[:,:4]=np.c_[pub+np.rint(delay*1000),src,pub,np.full(len(k),s)]
        e[:,4:4+payload.shape[1]]=payload[k]
        e[:,8]=k
        if s!=5:
            keep=rng.random(len(k))>=c.get('drop',0)
            if c.get('burst'):
                keep&=(k<900)|(k>=940)
            if s==2:
                fault=c.get('fault')
                if fault=='duplicate':
                    repeat=np.repeat(e[k==900],20,axis=0)
                    repeat[:,0]+=np.arange(1,21)*10000
                    blocks.append(repeat)
                    keep&=(k<=900)|(k>920)
                if fault=='order':
                    e[k==900,0]+=25000
                if fault in ('old','rollback','future'):
                    e[k==900,1]+={'old':-250000,'rollback':-35000,'future':5000}[fault]
            e=e[keep]
        blocks.append(e)
    all_e=np.vstack(blocks)
    event=all_e[np.argsort(all_e[:,0],kind='stable')]
    return np.ascontiguousarray(event[:,:8]),event[:,8].astype(int)

def run_paths(lib,h,y,c,seed):
    e,idx=schedule(y,c,seed)
    result=lib.observe(h,e)
    # A: synchronous source order before network effects. Also replay every B
    # selection through the independent batch bridge, including resets.
    direct=np.full((len(y),2,9),np.nan)
    for ch in (0,1):
        k=np.arange(0,len(y),1 if ch else 2)
        payload=y[k,10:13] if ch else y[k,3:6]
        cmd=y[k,14:17] if ch else np.c_[np.zeros((len(k),2)),y[k,13]]
        rows=np.c_[ORIGIN+k*10000,k==0,payload,y[k,6:10],cmd]
        direct[k,ch]=lib.direct(h,ch,rows)
        i=np.flatnonzero((result[:,0]>=2)&(e[:,3]==3+ch))
        if not len(i):
            continue
        u,r=result[i,2:4].astype(int).T
        check(np.all((e[u,1]<=e[i,1])&(e[u,0]<=e[i,0])&(e[i,0]-e[u,1]<=150000)),'非因果输入')
        if not ch:
            check(np.all((e[r,1]<=e[i,1])&(e[r,0]<=e[i,0])&(e[i,0]-e[r,1]<=150000)),'非因果姿态')
        rows=np.c_[e[i,1],result[i,0]==2,e[i,4:7],e[r,4:8] if not ch else np.zeros((len(i),4)),e[u,4:7]]
        check(np.array_equal(lib.direct(h,ch,rows),result[i,4:13]),'路径复算不一致')
    return dict(measure=y,event=e,tick=idx,response=result,direct=direct)
