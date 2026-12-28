"""Analytical tests using the compiled plant and a separate Python reference."""
import sys
import numpy as np
from tools.calibration import dynamics,profile
from .model import (nominal,BASE,H,M,J,G,B,E,WEAK,AUDIT,POS,SPIN,calibration,Library,
                    excitation,trim,full,power,X0,ID)
from .sampling import sensors,run_paths

def close(a,b=0,limit=1e-9):
    err=float(np.max(abs(np.asarray(a)-b)))
    assert err<=limit,(err,limit)
    return err

def python_eso(rows,eps):
    # Independent D0 sample-and-hold implementation, sech via cosh.
    def gain(x):
        return x/((.5+1/np.cosh(x))*eps)
    est=rows[0,:3].copy()
    out=[]
    for i,row in enumerate(rows):
        if i:
            y,u=rows[i-1,:3],rows[i-1,3:6]
            dt=rows[i,6]
            def derivative(h):
                return gain(y-h)+u
            a=derivative(est)
            b=derivative(est+a*dt/2)
            c=derivative(est+b*dt/2)
            d=derivative(est+c*dt)
            est=est+(a+2*b+2*c+d)*dt/6
        delta=row[:3]-est
        out.append(np.r_[delta,gain(delta)])
    return np.array(out)

def verify(lib):
    p=nominal()
    u=excitation('none',False)
    def run(cfg=p,rows=u,sub=10):
        z,rc=lib.plant(cfg,rows,sub)
        assert not rc,rc
        return z
    z=run()
    print('T01 hover',close(z[:,:13],X0))
    free=dict(p,mode=2)
    zf=run(free,u[:101])
    print('T02 fall',close(zf[-1,[2,5]],[G/2,G]))
    print('T03 moment',close(z[:,40:43]))
    open_p=dict(p,mode=0)
    for i in range(4):
        rows=u[:2].copy()
        rows[:,9:13]=np.linalg.solve(B,np.eye(4)[i])
        single=run(open_p,rows)[0]
        expected=np.array([-POS[i,1],POS[i,0],SPIN[i]*.018])*(full(16)-.2)
        close(single[40:43],expected)
        assert single[39]<0
    print('T04 four signs')
    for i in range(3):
        for sign in (-1,1):
            rows=u[:2].copy()
            rows[:,9+i]=.01*sign
            assert run(open_p,rows)[1,10+i]*sign>0
        print(f'T0{i+5} +/-')
    init=X0.copy()
    init[6:8]=np.sqrt(.5)
    print('T08 90deg',close(run(dict(open_p,initial=init),u[:1])[0,43:46],[0,G,G]))
    init=X0.copy()
    init[10:]=[2,3,-1]
    zz=run(dict(free,initial=init),u[:1001])
    momentum=zz[:,10:13]@J
    energy=(momentum*zz[:,10:13]).sum(axis=1)/2
    world=np.stack([dynamics.rotate(x[6:10],m) for x,m in zip(zz,momentum)])
    print('T09 10s',close(energy,energy[0],1e-8),close(world,world[0],1e-8))
    cg=np.array([.001,-.002,.003])
    row=run(dict(open_p,cg=cg),u[:1])[0]
    print('T10 CG',close(row[40:43],np.cross(-cg,[0,0,-M*G])))
    print('T11 tensor',close(row[46:49],np.linalg.solve(J,row[40:43])))
    lag=dict(open_p,rise=np.full(4,.01),fall=np.full(4,.025))
    rows=u[:101].copy()
    rows[1:31,12]=.6
    zz=run(lag,rows)
    print('T12 lag',close(zz[1:31,29],.6+(BASE['h']-.6)*np.exp(-np.arange(30)),1e-10),
          close(zz[31:,29],BASE['h']+(zz[31,29]-BASE['h'])*np.exp(-np.arange(70)*.4),1e-10))
    smooth=u[:101].copy()
    smooth[:,0]=.21
    smooth[:,3:6]=[.013,-.01,.005]
    initial=dict(open_p,initial=init)
    ends=[run(initial,smooth,s)[-1,:13] for s in (5,10,20)]
    early,late=np.max(abs(np.diff(ends,axis=0)),axis=1)
    print('T13 dt',early,late)
    assert late<early and late<=1e-6
    body=dynamics.Body(H)
    state=init.copy()
    for _ in range(1000):
        state,_=body.advance(state,.001,np.tile([0,0,-M*G,0,0,0],(3,1)),smooth[0,:3],smooth[0,3:6])
    print('Python Body',close(state,ends[1]))
    expected=np.column_stack((-np.sign(POS[:,1])/np.sqrt(2),np.sign(POS[:,0])/np.sqrt(2),SPIN,np.ones(4)))
    close(B,expected)
    close(B,np.array(AUDIT['mix'])[:,[0,1,2,5]]*[1,1,1,-1],1e-6)
    assert np.linalg.matrix_rank(E)==4 and list(WEAK)==[False]*3+[True,True,False]
    for b in (0,.4,1):
        x=np.linspace(0,1,101)
        close(power.inverse(power.relative(x,b),b),x)
    close(BASE['D'][1:],BASE['slope'][0]*np.array([.45,.45,.072]))
    close(np.linalg.solve(B,B@np.eye(4)),np.eye(4))
    close(BASE['D'][0]*BASE['h'],M*G)
    print('T14 mapping',BASE['D'])
    h=calibration()
    active=run(p,excitation())
    y=sensors(active[:,:13],active[:,13:17],{},9300)
    paths=run_paths(lib,h,y,{},9300)
    for ch in range(2):
        a=paths['direct'][::1 if ch else 2,ch]
        w=y[::1 if ch else 2]
        known=np.array([profile.attitude(h,r[10:13],r[14:17]) if ch else
                        profile.position(h,r[6:10],[0,0,r[13]]) for r in w])
        inputs=np.c_[w[:,10:13] if ch else w[:,3:6],known,np.full(len(w),.01 if ch else .02)]
        print('T15 path A',ch,close(a[:,:3],known,1e-6),close(a[:,3:],python_eso(inputs,.4 if ch else .5),1e-6))
    ideal=dict(p,idle=0,curve=0)
    op=trim(ideal)
    zi,rc=lib.plant(ideal,u,control=op)
    assert rc==0
    quiet=run_paths(lib,calibration(op),sensors(zi[:,:13],zi[:,13:17],{},9300),{},9300)
    print('ideal ESO',close(quiet['response'][:,10:13],0,1e-5))
    # Changing truth after measurement cannot change observation.
    c=dict(velocity=1,gyro=1,jitter=7,drop=.03)
    y=sensors(active[:,:13],active[:,13:17],c,9300)
    a=run_paths(lib,h,y,c,9300)
    active[:]=np.nan
    b=run_paths(lib,h,y,c,9300)
    assert all(np.array_equal(a[k],b[k],equal_nan=True) for k in a)
    print('repeat + isolation OK')
    for bad in [dict(mass=0),dict(J=np.diag([1,1,3])),dict(J=-J),dict(J=np.tril(J)),
                dict(cg=[np.inf,0,0]),dict(voltage=13),dict(efficiency=[1,0,1,1]),
                dict(identity='invalid'),dict(delay=-1),dict(curve=1.1)]:
        try:
            run(dict(p,**bad))
        except ValueError:
            continue
        raise AssertionError(bad)
    print('10 invalid rejected',ID)

if __name__=='__main__':
    verify(Library(sys.argv[1]))
