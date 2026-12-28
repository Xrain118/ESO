"""Reduce immutable run records. No shifting, censoring or trajectory alignment."""
import csv
import sys
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.stats import spearmanr
from tools.calibration.sensitivity import jacobian,spectrum
from .model import (B,POS,SPIN,WEAK,AUDIT,BASE,FIT,E,M,G,J,ID,TIME,calibration,trim,
                    nominal,full,AMP,check)
from .metrics import data,rms,CHANNELS
from .run import read,atomic,OUTPUT

def write(path,rows):
    with path.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)

def describe(r,stage):
    s=r['spec']
    row=dict(stage=stage,name=s['name'],section=s['section'],group=s.get('group'),seed=s['seed'],
             completed=r['completed'],status=r['stage'],reason=r['reason'],duration_s=r['duration_s'],
             side=s.get('side'),key=s.get('key'),x=s.get('x'),y=s.get('y'))
    if 'metrics' not in r:
        return row
    m=r['metrics']
    row.update(saturation=m['saturation'],resets=m['reset'],over=m['over'],
               reset_reasons=str(m['reasons']))
    for ch in CHANNELS:
        v=m[ch]
        for typ in ('external','equivalent'):
            for win in ('total','dynamic','steady','remaining'):
                row[f'{ch}_{typ}_{win}']=v[win][typ].get('rmse',[None])[-1]
        row.update({ch+'_'+k:v[k] for k in ('rate','integrated','longest_invalid_s','wrong_pair_rate')})
        row[ch+'_age_p95_ms']=v['age_ms'][1] if v['age_ms'] else None
        row[ch+'_false']=v['false'].get('rmse',[None])[-1]
        row[ch+'_network']=v['network_delta'].get('rmse',[None])[-1]
    return row

def responses(s,d):
    kind=s['kind']
    if kind not in ('force','torque','combo','slow','pulse','stress') and not kind.startswith('step'):
        return []
    axis=int(kind[4]) if kind.startswith('step') else 3 if kind in ('torque','stress') else 0
    ch,j=divmod(axis,3)
    _,k,h,x,q=data(d,ch)
    t=TIME[k]
    base=dict(name=s['name'],channel=CHANNELS[ch],axis='xyz'[j])
    end=7 if kind=='pulse' else 16
    load=(t>=6)&(t<end)
    off=(t>=end+5)&(t<end+8)
    if not np.any(load) or t[-1]<end:
        return [dict(base,reason='terminated_before_unload')]
    y=h[load,j]
    a=t[load]-6
    base.update(residual_rms=rms(h[off]),cross_peak=np.linalg.norm(np.delete(h[load],j,axis=1),axis=1).max(),
                cross_error_peak=np.linalg.norm(np.delete((h-x)[load],j,axis=1),axis=1).max())
    if kind.startswith('step') or kind=='pulse':
        amp=x[load,j].mean()
        if abs(amp)<1e-12:
            return [dict(base,reason='zero_amplitude')]
        ratio=y/amp
        def first(level):
            v=a[ratio>=level]
            return v[0] if len(v) else None
        t10,t90=first(.1),first(.9)
        last=np.flatnonzero(abs(ratio-1)>.05)
        index=last[-1]+1 if len(last) else 0
        settle=a[index] if index<len(a) and a[index]<=end-7 else None
        return [dict(base,amplitude=amp,delay_s=t10,t90_s=t90,
                     rise_s=t90-t10 if t90 is not None else None,
                     settle_s=settle,overshoot_pct=max(0,ratio.max()-1)*100,
                     final_ratio=ratio[a>=end-7].mean(),
                     reason='not_reached_90pct' if t90 is None else
                            'not_settled_5pct_1s' if settle is None else '')]
    freqs=[.2,.7] if kind=='combo' else [.05] if kind=='slow' else [.2]
    cols=[z for f in freqs for z in (np.sin(2*np.pi*f*a),np.cos(2*np.pi*f*a))]
    mat=np.array(cols+[np.ones(len(a))]).T
    fits=np.linalg.lstsq(mat,np.column_stack((x[load,j],q[load,j],y)),rcond=None)[0]
    rows=[]
    for i,f in enumerate(freqs):
        amps=fits[2*i]+1j*fits[2*i+1]
        for ref,target in enumerate(('external','equivalent')):
            if abs(amps[ref])<1e-12:
                rows.append(dict(base,hz=f,target=target,reason='zero_amplitude'))
            else:
                gain=amps[2]/amps[ref]
                rows.append(dict(base,hz=f,target=target,gain=abs(gain),phase_deg=np.angle(gain,deg=True)))
    return rows

def summary(rows,stage,group):
    sample=[r for r in rows if r['group']==group]
    ok=[r for r in sample if r['completed']]
    m=dict(stage=stage,group=group,n=len(sample),complete=len(ok),
           rejected=sum(x['status']=='parameters' for x in sample),
           numerical=sum(x['status']=='integration' for x in sample),
           controller=sum(x['status']=='controller' for x in sample),
           power=sum(x['status']=='power' for x in sample),
           saturation=sum(x.get('saturation',0)>0 for x in sample),
           reset_trials=sum(x.get('resets',0)>0 for x in sample),
           resets=sum(x.get('resets',0) for x in sample),
           over=sum(x.get('over') is True for x in sample),
           within=sum(x.get('over') is False for x in sample))
    for ch,b in zip(CHANNELS,[.1,.01]):
        for key in ('external_total','equivalent_total','equivalent_steady','rate'):
            k=ch+'_'+key
            vals=[r[k] for r in ok if r[k]!=None]
            m[k+'_n']=len(vals)
            if key=='equivalent_total':
                m[ch+'_over']=sum(v>b for v in vals)
            if vals:
                m[k+'_p50'],m[k+'_p95']=np.percentile(vals,[50,95])
    return m

def factors(r):
    f=r['spec']['factors']
    s=f['sensor']
    return dict(voltage=f['voltage'],eta_common=f['common_eta'],eta_spread=np.std(f['eta']),
        rise=f['tau'],fall=f['tau']*f['ratio'],physical=f['delay'],v=s['velocity'],
        gyro=s['gyro'],angle=s['angle'],jitter=s['jitter'],common=s['common'],loss=s['drop'],
        mass=f['m'],scale=f['curve_scale'],ratio=(1+f['curve_scale'])/(1+f['m']),
        Jdiag=np.linalg.norm(f['diag']),Jxy=f['xy'],yaw=f['yaw'],part_xy=np.linalg.norm(f['part'][:2]),
        part_z=f['part'][2])

def reduce_mc(folder,stage):
    rows=[]
    causes=[]
    targets=[]
    for path in sorted((folder/stage/'monte_carlo').glob('*.json')):
        r=read(path)
        row=describe(r,stage)
        rows.append(row)
        if row['group']=='D' and r['completed']:
            causes.append(factors(r))
            targets.append(row)
    associations=[]
    for ch in CHANNELS:
        for typ in ('external','equivalent'):
            target=ch+'_'+typ+'_total'
            for key in causes[0]:
                rho=spearmanr([r[key] for r in causes],[r[target] for r in targets])[0]
                associations.append(dict(stage=stage,target=target,factor=key,rho=rho,n=len(causes)))
    return rows,[summary(rows,stage,g) for g in 'ABCDE'],sorted(associations,key=lambda a:-abs(a['rho']))

def paired(d,ref,side):
    answer={}
    if side=='fixed':
        check(np.array_equal(d['plant'][:,13:17],ref['plant'][:len(d['plant']),13:17]),'fixed input')
    for ch,key in enumerate(CHANNELS):
        _,k,h,x,q=data(d,ch)
        _,k0,h0,x0,q0=data(ref,ch)
        _,ia,ib=np.intersect1d(k,k0,return_indices=True)
        for win,lo,hi in [('level',4,6),('dynamic',6,16),('total',4,24)]:
            mask=(k[ia]>=lo*100)&(k[ia]<hi*100)
            a,b=ia[mask],ib[mask]
            answer[f'{key}_{win}_n']=len(a)
            answer[f'{key}_{win}_delta']=rms(h[a]-h0[b])
            answer[f'{key}_{win}_eq_delta']=rms((h-q)[a]-(h0-q0)[b])
            answer[f'{key}_{win}_ext_delta']=rms((h-x)[a]-(h0-x0)[b])
    return answer

def ranks(rows):
    result=[]
    for ch,budget in zip(CHANNELS,[.1,.01]):
        for side in ('eso','body'):
            for key in sorted({r['key'] for r in rows if r['side']==side}):
                trials=[r for r in rows if r['side']==side and r['key']==key]
                metric=ch+'_dynamic_delta'
                limit=None
                reason='grid_end'
                peak=None
                for mag in sorted({abs(r['x']) for r in trials}):
                    pair=[r for r in trials if abs(r['x'])==mag]
                    if any(not r['completed'] for r in pair):
                        reason='incomplete'
                        break
                    if max(r[metric] for r in pair)>budget:
                        reason='over'
                        break
                    limit=mag
                target=0 if key=='diagonal' else 10 if key=='DY' else 5
                both=[r[metric] for r in trials if abs(r['x'])==target and r['completed']]
                if both:
                    peak=max(both)
                result.append(dict(channel=ch,side=side,key=key,step=target,peak=peak,budget=budget,
                    last_within=limit,stop=reason,unit='mm' if key.startswith('cg') else '%'))
    return sorted(result,key=lambda r:-(r['peak'] or 0))

def local_rank(d):
    info={}
    for ch,key in enumerate(CHANNELS):
        i,k,*_=data(d,ch)
        e=d['event']
        r=d['response']
        cmd=e[r[i,2].astype(int),4:7]
        rows=np.c_[e[i,1],np.zeros(len(i)),e[i,4:7],np.zeros((len(i),4)),cmd]
        jac=jacobian(calibration(),'attitude' if ch else 'position',rows,r[i,4:7])
        for win,a,b in [('level',400,600),('dynamic',600,1600)]:
            info[key+'_'+win]=spectrum(jac[(k>=a)&(k<b)])
    return info

def loadraw(path):
    with np.load(path.with_suffix('.npz')) as f:
        return dict(f)

def analyze(folder,out):
    check(OUTPUT.resolve() in out.resolve().parents,'output')
    out.mkdir()
    root=folder/'standard'
    ref=loadraw(root/'deterministic/reference.npz')
    model=dict(identity=ID,geometry=POS,spin=SPIN,allocation=B,effectiveness=E,weak=WEAK,
               px4_delta=np.max(abs(B-np.array(AUDIT['mix'])[:,[0,1,2,5]]*[1,1,1,-1])),
               rank=np.linalg.matrix_rank(E),operating=BASE,amplitude=AMP,
               spectrum=local_rank(ref),fit=FIT)
    atomic(out/'model.json',model)
    rows=[]
    response=[]
    for f in sorted(root.glob('*/*.json')):
        r=read(f)
        row=describe(r,'standard')
        if 'trim' in r:
            op=r['trim']
            row.update(h=op['h'],DT=op['D'][0],DR=op['D'][1],DP=op['D'][2],DY=op['D'][3],
                       extra_N=op['total_extra_N'],slope0=op['slope'][0],
                       roll_Nm=min(op['reserve'][0]),pitch_Nm=min(op['reserve'][1]),yaw_Nm=min(op['reserve'][2]))
        if row['section']=='mismatch' and row['completed']:
            row.update(paired(loadraw(f),ref,row['side']))
        if row['section']=='disturbance':
            response+=responses(r['spec'],loadraw(f))
        rows.append(row)
    write(out/'standard.csv',rows)
    write(out/'response.csv',response)
    write(out/'ranking.csv',ranks(rows))
    tables=[reduce_mc(folder,t) for t in ('formal','review')]
    for name,parts in zip(('trials','groups','association'),zip(*tables)):
        write(out/(name+'.csv'),parts[0]+parts[1])
    allrows=rows+tables[0][0]+tables[1][0]
    write(out/'exceptions.csv',[r for r in allrows if not r['completed'] or r.get('resets') or
                                 r.get('saturation') or r.get('over')!=False])
    print(Counter(r['status'] for r in allrows),model['spectrum'])

if __name__=='__main__':
    analyze(*map(Path,sys.argv[1:]))
