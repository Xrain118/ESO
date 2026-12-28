"""Derived tables for interpreting fixed windows. No pass/fail reclassification."""
import sys
from pathlib import Path
import numpy as np
from .run import read
from .metrics import CHANNELS,data
from .analyze import loadraw,write
from .model import BASE,M,G,full

def details(folder,out):
    out.mkdir()
    contrast=[]
    for stage in ('formal','review'):
        for group in ('C','D'):
            all_cases=[read(p) for p in sorted((folder/stage/'monte_carlo').glob(group+'*.json'))]
            for high in (False,True):
                subset=[r for r in all_cases if (r['sensor']['jitter']>=10)==high]
                values=[r['metrics'] for r in subset if r['completed']]
                contrast.append(dict(stage=stage,group=group,jitter_cap_ms='10..12' if high else '0..<10',
                    n=len(subset),complete=len(values),resets=sum(r['reset'] for r in values),
                    FRD_equivalent_median=np.median([r['FRD']['total']['equivalent']['rmse'][-1] for r in values])))
    write(out/'jitter.csv',contrast)
    records=[]
    for f in sorted((folder/'standard').glob('*/*.json')):
        r=read(f)
        if not r['completed']:
            continue
        for ch in CHANNELS:
            stats=r['metrics'][ch]
            records.append(dict(name=f.stem,channel=ch,estimate_peak=stats['estimate'].get('peak',[None])[-1],
                signed_bias_xyz=stats['estimate'].get('bias',[])[:3] or None,
                estimate_rms=stats['estimate'].get('rmse',[None])[-1],
                resets=r['metrics']['reset'],rate=stats['rate'],invalid_fraction=1-stats['rate'],
                longest_gap_s=stats['longest_invalid_s'],age_ms=stats['age_ms'],pair_ms=stats['gap_ms'],
                recovery_s=stats['reset_recovery_s'],reason=stats.get('reason')))
    write(out/'timing.csv',records)
    rows=[]
    for name in ('linear','curve','lag','voltage','noise','delayed'):
        metrics=read(folder/'standard/deterministic'/(name+'.json'))['metrics']
        row=dict(name=name)
        for label in CHANNELS:
            for typ in ['external','equivalent']:
                key=label+'_'+typ
                row[key]=metrics[label]['total'][typ]['rmse'][-1]
                row[key+'_increment']=row[key]-rows[-1][key] if rows else None
        rows.append(row)
    write(out/'increments.csv',rows)
    q=BASE['h']
    print('low voltage fixed h deficit N',4*(.2+(full(14)-.2)*q*(.6+.4*q))-M*G)
    print('secant/tangent',BASE['D'][0]/BASE['jacobian'][3,3])
    # Physical capture time versus declared source time (sensor and pair skew).
    checks=[]
    for f in sorted((folder/'standard/timing').glob('*.npz')):
        d=loadraw(f)
        for ch,label in enumerate(CHANNELS):
            i,k,*_=data(d,ch)
            u=d['response'][i,2].astype(int)
            age=(k-d['tick'][u])*10
            assert (age>=0).all()
            checks.append(dict(name=f.stem,channel=label,integrations=len(i),
                actual_command_gap_p95_ms=np.percentile(age,95) if len(i) else None,
                noncontemporaneous=np.mean(age!=0) if len(i) else None,
                declared_gap_p95_ms=np.percentile((d['event'][i,1]-d['event'][u,1])/1000,95) if len(i) else None,
                reason=None if len(i) else 'no_integrated_samples'))
    write(out/'capture.csv',checks)

if __name__=='__main__':
    details(*map(Path,sys.argv[1:]))
