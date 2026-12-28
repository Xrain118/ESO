"""Synthetic parameters, equilibrium and host-only numeric bindings."""
import ctypes as ct
from pathlib import Path
import numpy as np
from tools.calibration import allocation, inertia, power
from tools.calibration.common import G, load, check, arr, ROOT
from tools.calibration.replay import JKEY

HERE = Path(__file__).resolve().parent
FIX = HERE.parent / 'calibration/fixtures'
H = load(FIX/'test_only.json')
Q = load(FIX/'quad.json')
ID = 'synthetic_test_only'
assert H['identity'] == Q['kind'] == ID and Q['mass_kg'] == 1.6
M = H['mass_kg']
J = np.reshape(H[JKEY], (3,3))
AUDIT = load(ROOT/'output/m9-d1/delivery/blank/audit.json')
E, WEAK = allocation.effectiveness(*(AUDIT[k] for k in ('pos','axis','ct','km')))
B = allocation.normalized(E)[:,[0,1,2,5]] * [1,1,1,-1]
POS = np.array([[1,1,0],[-1,-1,0],[1,-1,0],[-1,1,0]])*.45/np.sqrt(8)
SPIN = np.array([1,1,-1,-1])
FIT = [power.fit([p for p in Q['points'] if p['voltage']==v],Q['curve'],bootstrap=False)
       for v in (14,16)]
for f in FIT:
    assert abs(f['factor']-.4)<1e-12 and f['idle_N']==.2
    assert np.allclose(f['q_coeff_Nm'],.018*np.array([.2,.6*(f['full_N']-.2),.4*(f['full_N']-.2)]),atol=1e-12,rtol=0)
FULL = [f['full_N'] for f in FIT]
N = 2400
TIME = np.arange(N)/100
X0 = np.eye(13)[6]

def nominal():
    return dict(identity=ID, mass=M, J=J.copy(), cg=np.zeros(3), efficiency=np.ones(4),
                rise=np.zeros(4), fall=np.zeros(4), idle=.2, curve=.4, factor=0.,
                voltage=16., delay=0, mode=1, initial=X0.copy())

def full(volts):
    check(np.all((np.asarray(volts)>=14)&(np.asarray(volts)<=16)), '电压越界')
    return np.interp(volts,[14,16],FULL)

def trim(p,volts=None):
    check(p['identity']==ID,'身份不符')
    m=p['mass']
    j=arr(p['J'],(3,3))
    inertia.assess(j)
    check(np.linalg.eigvalsh(j)[-1]<=np.linalg.eigvalsh(j)[:2].sum(),'主惯量三角约束')
    eta=arr(p['efficiency'],(4,))
    v=p['voltage'] if volts is None else volts
    idle,a,b=p['idle'],p['curve'],p['factor']
    check(min(eta)>0 and 0<=idle<full(v) and 0<=a<=1 and 0<=b<=1 and np.isfinite(m) and m>0,'无效动力参数')
    r=POS-arr(p['cg'],(3,))
    mapping=np.array([-r[:,1],r[:,0],.018*SPIN,np.ones(4)])
    loads=np.linalg.solve(mapping,[0,0,0,m*G])
    lo,hi=idle*eta,full(v)*eta
    check(np.all((loads>lo)&(loads<hi)), '无可行悬停')
    x=power.inverse((loads-lo)/(hi-lo),a)
    u=power.relative(x,b)
    cmd=np.linalg.solve(B,u)
    slope=(hi-lo)*(1-a+2*a*x)/(1-b+2*b*x)
    jac=(mapping*slope)@B
    limits=[]
    for direction in np.linalg.inv(mapping).T:
        nz=direction!=0
        bounds=np.stack([(hi-loads)[nz],(lo-loads)[nz]])/direction[nz]
        limits.append([-np.max(bounds.min(axis=0)),np.min(bounds.max(axis=0))])
    return dict(voltage=v,h=cmd[3],trim=cmd[:3],u=u,drive=x,signal=1100+800*x,loads=loads,
                lower=loads-lo,upper=hi-loads,margin=np.minimum(u,1-u),
                reserve=np.array(limits),total_extra_N=hi.sum()-m*G,
                D=np.r_[m*G/cmd[3],jac.diagonal()[:3]],slope=slope,jacobian=jac)

BASE=trim(nominal())
AMP=np.r_[np.repeat(.02*M*G,3),.005*BASE['reserve'][:3].min(axis=1)]

def calibration(op=BASE):
    return dict(H, cg_frd_m=[0.]*3, thrust_n_per_unit=op['D'][0],
                torque_nm_per_unit=list(op['D'][1:]),source='D3 synthetic equilibrium')

def vector(h):
    check(h['identity']==ID,'非测试身份')
    j=arr(h[JKEY],(9,)).reshape(3,3)
    inertia.assess(j)
    eig=np.linalg.eigvalsh(j)
    check(eig[2]<=eig[0]+eig[1],'主惯量三角约束')
    check(min([h['mass_kg'],h['thrust_n_per_unit'],*h['torque_nm_per_unit']])>0,'非法标定')
    return arr([h['mass_kg'],*h[JKEY],h['thrust_n_per_unit'],*h['torque_nm_per_unit'],
                *h['position_alpha'],*h['position_epsilon'],h['w'],h['d'],
                h['min_dt_us']/1e6,h['max_dt_us']/1e6,*h['attitude_alpha'],*h['attitude_epsilon']],(30,))

def excitation(kind='multi',track=True):
    t=TIME-6
    active=(t>=0)&(t<10)
    u=np.zeros((N,14))
    if track:
        u[active,6:9]=np.sin(t[active,None]*[1.3,1.7,2.1])*[.35,.25,.15]
    if kind=='multi':
        u[active,:6]=AMP*[1,-.7,.5,.6,-.5,.8]
    elif kind.startswith('step'):
        i=int(kind[4])
        u[active,i]=AMP[i]*(1 if kind[-1]=='p' else -1)
    elif kind=='pulse':
        u[active&(t<1),0]=AMP[0]
    elif kind=='stress':
        u[active,3]=190*AMP[3]
    elif kind in ('force','torque','slow','combo'):
        i=3 if kind=='torque' else 0
        freq=.05 if kind=='slow' else .2
        wave=np.sin(2*np.pi*freq*t)
        if kind=='combo':
            wave=.65*wave+.35*np.sin(2*np.pi*.7*t)
        u[active,i]=wave[active]*AMP[i]
    else:
        check(kind=='none','未知扰动')
    u[:,12]=BASE['h']
    u[:,13]=full(16)
    return u

class Library:
    def __init__(self,path):
        self.lib=ct.CDLL(str(Path(path).resolve()))
        buf=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        self.lib.plant.argtypes=self.lib.replay.argtypes=[ct.c_int,ct.c_int,buf,buf,buf]
        self.lib.observe.argtypes=[ct.c_int,buf,buf,buf]

    def plant(self,p,u,sub=10,control=BASE):
        trim(p)
        up,down=[arr(p[k],(4,)) for k in ('rise','fall')]
        steps=p['delay']*sub/10
        check(sub in (5,10,20) and 0<=steps<=1000 and steps==int(steps) and min(*up,*down)>=0,'时间参数错误')
        check(p['mode'] in (0,1,2) and abs(np.linalg.norm(np.array(p['initial'])[6:10])-1)<1e-10,'初态错误')
        u=np.ascontiguousarray(u,dtype=float)
        check(u.shape==(len(u),14) and len(u)>0 and np.isfinite(u).all() and
              np.all((u[:,13]>=FULL[0])&(u[:,13]<=FULL[1])),'激励非法')
        params=arr([p['mass'],*np.ravel(p['J']),*p['cg'],*p['efficiency'],*up,*down,
                    p['idle'],p['curve'],p['factor'],steps,p['mode'],*B.T.ravel(),
                    control['h'],*control['D'][1:],*J.ravel(),*p['initial']],(72,))
        z=np.zeros((len(u),50))
        rc=self.lib.plant(len(u),sub,params,u,z)
        return z[:abs(rc) or len(z)],rc

    def observe(self,h,events):
        check(events.shape==(len(events),8) and np.isfinite(events).all(),'事件非法')
        out=np.zeros((len(events),14))
        out[:,[2,3,13]]=-1
        rc=self.lib.observe(len(events),vector(h),events,out)
        check(rc==0,f'D0 路径 B 分歧或输入错误 {rc}')
        return out

    def direct(self,h,angular,rows):
        p=vector(h)
        if angular:
            p[14:20]=p[24:30]
        out=np.empty((len(rows),9))
        check(rows.shape==(len(rows),12) and np.isfinite(rows).all(),'复算输入错误')
        rc=self.lib.replay(angular,len(rows),p,np.ascontiguousarray(rows),out)
        check(rc==0,f'路径 A 失败 {rc}')
        return out
