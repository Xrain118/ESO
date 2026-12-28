"""Offline, prescribed-input six degree of freedom plant. SI, NED world, FRD body."""
import numpy as np

from . import inertia, power
from .common import G, arr, check
from .replay import JKEY


def rotate(q, f):
    """Body to world. RK4 intermediate quaternions need not be exactly unit length."""
    w,x,y,z=q
    s=2/(q@q)
    a,b,c=f
    return np.array([
        a+s*(-(y*y+z*z)*a+(x*y-w*z)*b+(x*z+w*y)*c),
        b+s*((x*y+w*z)*a-(x*x+z*z)*b+(y*z-w*x)*c),
        c+s*((x*z-w*y)*a+(y*z+w*x)*b-(x*x+y*y)*c)])


class Body:
    """State is position, velocity, quaternion wxyz and body angular velocity."""
    def __init__(self,h):
        self.mass=float(arr(h["mass_kg"],()))
        check(self.mass>0,"非法质量")
        self.j=arr(h[JKEY],(9,)).reshape(3,3)
        inertia.assess(self.j)
        self.inv=np.linalg.solve(self.j,np.eye(3))

    def angular(self,rates,torque):
        a,b,c=rates
        x,y,z=self.j@rates
        return self.inv@(torque-[b*z-c*y,c*x-a*z,a*y-b*x])

    def rhs(self,state,wrench,force_ned,torque_frd):
        q=state[6:10]
        w,x,y,z=q
        a,b,c=state[10:]
        dy=np.empty(13)
        dy[:3]=state[3:6]
        dy[3:6]=(rotate(q,wrench[:3])+force_ned)/self.mass
        dy[5]+=G
        dy[6:10]=.5*np.array([-x*a-y*b-z*c,w*a+y*c-z*b,w*b+z*a-x*c,w*c+x*b-y*a])
        dy[10:]=self.angular(state[10:],wrench[3:]+torque_frd)
        return dy

    def advance(self,y,dt,stages,force_ned,torque_frd):
        # The same held command, voltage and external wrench span all four stages.
        k1=self.rhs(y,stages[0],force_ned,torque_frd)
        k2=self.rhs(y+.5*dt*k1,stages[1],force_ned,torque_frd)
        k3=self.rhs(y+.5*dt*k2,stages[1],force_ned,torque_frd)
        k4=self.rhs(y+dt*k3,stages[2],force_ned,torque_frd)
        result=y+(dt/6)*(k1+2*k2+2*k3+k4)
        norm=np.linalg.norm(result[6:10])
        check(np.isfinite(result).all() and abs(norm-1)<1e-5,"积分发散或步长过大")
        result[6:10]/=norm
        return result,k1


def initial():
    y=np.zeros(13)
    y[6]=1
    return y


def curve_bank(fits):
    """One six-coefficient polynomial (F,Q) for every V and rotor."""
    bank={}
    for f in fits:
        v,r=f["voltage"],f["rotor"]
        group=bank.setdefault(v,{})
        check(r not in group and v>0,"电压或曲线重复")
        span=f["full_N"]-f["idle_N"]
        a=f["factor"]
        check(0<=a<=1 and span>0 and f["idle_N"]>=0 and not f["boundary_warning"],"动力拟合无效或触及边界")
        check(f["q_coeff_Nm"] is not None and f["q_range"]==[0,1],"缺少覆盖有效端点的反扭矩依据")
        q=arr(f["q_coeff_Nm"],(3,))
        probes=[0.,1.]
        if q[2]>0:
            probes.append(np.clip(-q[1]/(2*q[2]),0,1))
        check(min(np.polynomial.polynomial.polyval(probes,q))>=-1e-12 and q.sum()>q[0],"反扭矩拟合非法")
        group[r]=[f["idle_N"],span*(1-a),span*a,*q]
    check(bool(bank),"无动力曲线")
    v=np.array(sorted(bank))
    coeff=[]
    for voltage in v:
        group=bank[voltage]
        check(set(group)=={"all"} or set(group)==set(range(4)),"每个电压需要同型或独立四路")
        coeff.append([group["all"]]*4 if "all" in group else [group[i] for i in range(4)])
    return v,arr(coeff,(len(v),4,6))


def interpolate(bank,volts):
    v,c=bank
    check(np.isfinite(volts).all() and np.min(volts)>=v[0] and np.max(volts)<=v[-1],"禁止电压外推")
    if len(v)==1:
        return np.broadcast_to(c,(len(volts),4,6))
    hi=np.clip(np.searchsorted(v,volts),1,len(v)-1)
    lo=hi-1
    ratio=((volts-v[lo])/(v[hi]-v[lo]))[:,None,None]
    return c[lo]+ratio*(c[hi]-c[lo])


def lag(target,dt,up,down):
    """Exact held-target response at the start, midpoint and end of each interval."""
    check(dt>0 and min(up,down)>0 and np.isfinite([dt,up,down]).all(),"响应时间必须为正")
    out=np.empty((len(target),3,4))
    x=target[0].copy()
    rise,fall=np.exp(-.5*dt/np.array([up,down]))
    for i,u in enumerate(target):
        decay=np.where(u>=x,rise,fall)
        out[i,0]=x
        out[i,1]=u+(x-u)*decay
        x=u+(out[i,1]-u)*decay
        out[i,2]=x
    return out


class Propulsion:
    def __init__(self,motors,fits,audit):
        check(len(motors)==4 and all(type(m["motor"]) is int and m["motor"]==i+1 and
            type(m["rotor"]) is int and m["rotor"]==i for i,m in enumerate(motors)),"电机顺序错误")
        spins=[m["spin"] for m in motors]
        check(spins==audit["spin"] and spins[0]==spins[1]!=spins[2]==spins[3] and
              set(spins)=={"CW","CCW"},"电机旋向与分配器不一致")
        self.sign=np.array([1 if s=="CCW" else -1 for s in spins])
        self.pos=arr([m["pos"] for m in motors],(4,3))
        axis=arr([m["axis"] for m in motors],(4,3))
        norm=np.linalg.norm(axis,axis=1)
        check(np.all(abs(norm-1)<.001) and max(axis[:,2])<0,"电机轴向非法")
        self.axis=axis/norm[:,None]
        self.mix=arr(audit["mix"],(4,6))[:,[0,1,2,5]]
        self.mix[:,3]*=-1
        check(audit["rank"]==4 and np.linalg.matrix_rank(self.mix)==4 and
              min(self.mix[:,3])>0 and audit["svd_max_delta"]<=1e-4,"分配器异常")
        self.factor=audit["factor"]
        self.bank=curve_bank(fits)

    def series(self,commands,volts,scale,dt,up,down,delay_steps):
        # Positive collective is the last command component. Saturation is a
        # diagnostic hard clip only, never PX4's sequential desaturation.
        raw=commands@self.mix.T
        target=power.inverse(np.clip(raw,0,1),self.factor)
        delayed=target[np.maximum(np.arange(len(target))-delay_steps,0)]
        drive=lag(delayed,dt,up,down)
        coefficients=interpolate(self.bank,volts)
        c=[coefficients[:,None,:,i] for i in range(6)]
        f=(c[0]+drive*(c[1]+drive*c[2]))*scale
        q=np.maximum(0,c[3]+drive*(c[4]+drive*c[5]))*scale
        forces=f@self.axis
        moments=f@np.cross(self.pos,self.axis)-(q*self.sign)@self.axis
        stages=np.concatenate((forces,moments),axis=2)
        return stages,dict(raw=raw,target=target,delayed=delayed,drive=drive[:,0],
                           thrust_N=f[:,0],reaction_Nm=q[:,0])

