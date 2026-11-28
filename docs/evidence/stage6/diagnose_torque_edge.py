"""Window-sensitivity diagnosis only; never changes the frozen acceptance result."""
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

case=Path(sys.argv[1]);out=Path(__file__).resolve().parent
flight=json.loads((case/'flight.json').read_text())
truth=np.load(case/'truth.npz');stamp=flight['phases_us']['load_3']
i=np.argmin(abs(truth['attitude_us'].astype(float)-stamp))
w,x,y,z=truth['attitude'][i];v=-np.array([x,y,z])
# Frozen pulse removal: ENU delta [-.012, +.014, -.010] Nm.
ned=np.array([.014,-.012,.010]);delta=2*np.cross(v,ned)
body=ned+w*delta+np.cross(v,delta)
expected=body/np.array([.02455,.02445,.04520])
t=(truth['rate_us'].astype(float)-stamp)*1e-6
projected=truth['rate']@expected/(expected@expected)
rows=[]
for lo,hi in ((.004,.020),(.008,.040),(.004,.060),(.008,.080),(.015,.090)):
    before=(t>=-hi)&(t<=-lo);after=(t>=lo)&(t<=hi)
    if before.sum()<3 or after.sum()<3:
        rows.append(dict(window_s=[lo,hi],ratio=None,reason='Insufficient truth samples',
                         samples_before=int(before.sum()),samples_after=int(after.sum()),frozen_acceptance=False))
        continue
    a=np.polyfit(t[before],projected[before],1)[0]
    b=np.polyfit(t[after],projected[after],1)[0]
    rows.append(dict(window_s=[lo,hi],before_slope=float(a),after_slope=float(b),ratio=float(b-a),
                     frozen_acceptance=lo==.015))
metrics=json.loads((out/'t13_report/evidence/t13/metrics.json').read_text())
official=next(r for r in metrics if (r['seed'],r['mode'])==(flight['seed'],flight['mode']))
assert abs(rows[-1]['ratio']-official['torque_step_ratio'][1])<1e-10
(out/'torque_edge_diagnosis.json').write_text(json.dumps(dict(seed=flight['seed'],mode=flight['mode'],
    note='Supplementary window sensitivity; the 15–90 ms original criterion and failure remain unchanged.',
    event_px4_us=stamp,windows=rows),indent=2)+'\n')
mask=(t>=-.20)&(t<=.20)
fig,ax=plt.subplots(figsize=(9,4))
ax.plot(t[mask]*1000,projected[mask],color='#255b86',lw=1.4,label='Projected truth angular velocity')
for sign in (-1,1):ax.axvspan(sign*.015*1000,sign*.090*1000,color='#c08b2f',alpha=.18)
ax.axvline(0,color='#aa3030',ls='--',lw=1)
ax.set(xlabel='Time from recorded torque-removal event [ms]',ylabel='Rate projected onto expected acceleration [s]',
       title=f"1302 / mode 3 — frozen removal-step ratio {rows[-1]['ratio']:.5f} (required > 0.1)")
ax.grid(alpha=.2);ax.legend(loc='best');fig.tight_layout()
fig.savefig(out/'torque_edge_diagnosis.png',dpi=150);plt.close(fig)
print(json.dumps(rows,indent=2))
