"""Pre-registered cases. All errors are artificial, never flight settings."""
import numpy as np
from .model import (M,J,BASE,ID,JKEY,AMP,nominal,calibration,trim,full,
                    TIME,excitation,inertia)
from tools.calibration.sensitivity import direction

GRID=[1,2,5,10,20]
CHANGES={'mass':GRID,'DT':GRID,'DR':[5,10,20,30],'DP':[5,10,20,30],
         'DY':[10,20,30,50], **{k:[2,5,10,20,30] for k in ('Jxx','Jyy','Jzz')},
         **{k:GRID for k in ('Jxy','Jxz','Jyz','mDT','opposite','Jtorque','Jall')},
         'diagonal':[0]}
SIZES=dict(smoke=(9301,20),pilot=(9302,100),formal=(9303,1000),review=(19303,200))

def case(section,name,kind='multi',track=True,**keys):
    return dict(identity=ID,section=section,name=name,kind=kind,track=track,seed=9300,**keys)

def signed(values):
    return sorted(set(values+[-i for i in values]))

def matrix():
    def det(name,**kw):
        return case('deterministic',name,'none',**kw)
    yield det('ideal',ideal=True,track=False)
    yield det('hover',track=False)
    yield det('open',op='wave')
    yield case('deterministic','reference')
    yield det('linear',ideal=True)
    yield det('curve')
    yield det('lag',tau=20)
    yield det('voltage',tau=20,ramp=True)
    noise=dict(velocity=1,gyro=1,angle=1)
    yield det('noise',tau=20,ramp=True,sensor=noise)
    yield det('delayed',tau=20,ramp=True,sensor=dict(noise,input=20),delay=10)
    for k in [f'step{i}{s}' for i in range(6) for s in 'pn']+['pulse','force','torque','combo','slow','multi']:
        yield case('disturbance',k,k,False)
    yield case('disturbance','open_force','step0p',False,op='fixed')
    for side in ('eso','body','fixed'):
        for key,grid in CHANGES.items():
            if side!='eso' and key in ('DT','DR','DP','DY','mDT','opposite','Jtorque'):
                continue
            for x in signed(grid):
                yield case('mismatch',f'{side}_{key}_{x}',side=side,key=key,x=x)
        if side!='eso':
            for key,grid in [('gain',GRID)]+[('cg'+a,[1,3,5,10,20]) for a in 'xyz']:
                for x in signed(grid):
                    yield case('mismatch',f'{side}_{key}_{x}',side=side,key=key,x=x)
    for x in signed(GRID):
        for key in ('mDT','Jtorque','coupled'):
            yield case('mismatch',f'both_{key}_{x}',side='both',key=key,x=x)
    for x in signed([0,5,10,20]):
        for y in signed([0,5,10,20]):
            yield case('mismatch',f'grid_{x}_{y}',side='grid',x=x,y=y)
    def motor(name,**kw):
        return case('propulsion',name,'none',**kw)
    for ms in [0,5,10,20,40,80]:
        yield motor('tau'+str(ms),tau=ms)
    yield motor('asym',tau=10,down=25)
    yield motor('different',tau=[5,10,20,40],down=[10,20,30,50])
    for x in signed([2,5,10]):
        yield motor('eta'+str(x),eta=[1+x/100,1,1,1])
    yield motor('multiple',eta=[1.05,.97,1.02,.96])
    for a in [.35,.45]:
        yield motor('fit'+str(a),curve=a)
    for key in ('ramp','sag'):
        yield motor(key,**{key:True})
    for v in (14,15,16):
        for fac in (0,.4):
            for recalc in (False,True):
                yield motor(f'V{v}_b{fac}_{int(recalc)}',voltage=v,factor=fac,recalc=recalc)
    def timing(name,**kw):
        return case('timing',name,sensor=kw)
    for key in ('velocity','drift','angle','gyro','bias','vibration','m0','burst'):
        yield timing(key,**{key:1})
    for key in ('filter','physical','input','common'):
        for ms in [0,5,10,20,40,60,100]:
            yield timing(key+str(ms),**{key:ms})
    for loss in (0,1,3,5,10):
        yield timing('loss'+str(loss),drop=loss/100)
    for key in ('old','duplicate','rollback','order','future'):
        yield timing(key,fault=key)
    yield timing('jitter',jitter=15)
    yield timing('skew',skew=15)
    yield timing('combined',**noise,jitter=8,input=10,drop=.03,filter=10,bias=1)
    yield case('disturbance','stress','stress',False)
    for k in ('high','low'):
        yield motor(k,op=k)

def random_cases(stage):
    seed,n=SIZES[stage]
    for i in range(n):
        group='ABCDE'[i%5]
        child=int(np.random.SeedSequence([seed,i]).generate_state(1)[0])
        rng=np.random.default_rng(child)
        def sym(a,size=None):
            return rng.uniform(-a,a,size)
        factors={}
        if group in 'AD':
            factors.update(m=sym(.05),curve_scale=sym(.05),diag=sym(.1,3),xy=sym(.05),yaw=sym(.1))
        if group in 'BD':
            factors.update(voltage=rng.uniform(14,16),common_eta=sym(.03),eta=sym(.02,4),
                           tau=rng.uniform(5,40),ratio=rng.uniform(1,1.6),delay=int(rng.integers(21)))
        if group in 'CD':
            factors['sensor']=dict(velocity=rng.uniform(0,2),gyro=rng.uniform(0,2),
                angle=rng.uniform(0,2),common=int(rng.integers(41)),jitter=rng.uniform(0,12),
                drop=rng.uniform(0,.05))
        if group=='D':
            factors['part']=sym(.015,3)
        if group=='E':
            factors.update(scale_m=sym(.1),scale_j=sym(.1))
        spec=case('monte_carlo',f'{group}{i:04}',stage=stage,group=group,index=i,
                  global_seed=seed,factors=factors)
        spec['seed']=child
        yield spec

def prepare(spec):
    p=nominal()
    s=spec
    random=s.get('factors',{})
    c=s.get('sensor',random.get('sensor',{}))
    tau=s.get('tau',random.get('tau',0))
    p.update(rise=np.broadcast_to(tau,(4,))*.001,
             fall=np.broadcast_to(s.get('down',tau),(4,))*.001*random.get('ratio',1),
             delay=c.get('physical',s.get('delay',random.get('delay',0))),
             voltage=s.get('voltage',random.get('voltage',16)),
             factor=s.get('factor',0),curve=s.get('curve',.4),
             efficiency=np.array(s.get('eta',np.ones(4)+random.get('common_eta',0)+random.get('eta',0))))
    if s.get('ideal'):
        p.update(curve=0,idle=0)
    # Controller uses a common initial-voltage trim in both fixed and re-fit
    # calibration comparisons. Plant variations use the same nominal controller.
    ctrl=BASE
    if s.get('ideal') or 'recalc' in s:
        ctrl=trim(p)
    h=calibration(ctrl if s.get('ideal') or s.get('recalc') else BASE)
    j=J.copy()
    d=np.array([h['thrust_n_per_unit'],*h['torque_nm_per_unit']])
    if 'm' in random:
        h['mass_kg']*=1+random['m']
        d*=1+random['curve_scale']
        d[3]*=1+random['yaw']
        j+=np.diag(J.diagonal()*random['diag'])+direction(J,'Jxy')*random['xy']
    if 'part' in random:
        r=np.array(random['part'])
        p['cg']=.2*r/M
        p['J']=J+inertia.parallel(.2,r)-inertia.parallel(M,p['cg'])
    if 'scale_m' in random:
        h['mass_kg']*=1+random['scale_m']
        d[0]*=1+random['scale_m']
        j*=1+random['scale_j']
        d[1:]*=1+random['scale_j']
    side=s.get('side')
    if side:
        key=s.get('key','')
        x=s['x']/100
        if side=='grid':
            h['mass_kg']*=1+x
            d[0]*=1+s['y']/100
        if side in ('eso','both'):
            if key in ('mass','mDT','coupled'):
                h['mass_kg']*=1+x
            if key=='opposite':
                h['mass_kg']*=1-x
            if key in ('DT','opposite','mDT','coupled'):
                d[0]*=1+x
            if key in ('DR','DP','DY'):
                d[1+'RPY'.index(key[-1])]*=1+x
            if key in ('Jall','Jtorque','coupled'):
                j*=1+x
                if key!='Jall':
                    d[1:]*=1+x
            elif key.startswith('J'):
                j+=x*direction(J,key)
            if key=='diagonal':
                j=np.diag(j.diagonal())
        if side in ('body','fixed','both'):
            if key in ('mass','mDT','coupled'):
                p['mass']*=1+x
            if key in ('Jall','Jtorque','coupled'):
                p['J']*=1+x
            elif key.startswith('J'):
                p['J']+=x*direction(J,key)
            if key=='diagonal':
                p['J']=np.diag(J.diagonal())
            if key.startswith('cg'):
                p['cg']['xyz'.index(key[-1])]=s['x']*.001
            if key in ('gain','coupled'):
                p['efficiency']*=1+x
    h[JKEY]=j.ravel().tolist()
    h['thrust_n_per_unit']=d[0]
    h['torque_nm_per_unit']=list(d[1:])
    u=excitation(s['kind'],s['track'])
    voltage=np.full(len(TIME),p['voltage'],float)
    if s.get('ramp'):
        voltage=16-2*np.clip((TIME-6)/10,0,1)
    if s.get('sag'):
        voltage[(TIME>=6)&(TIME<16)]=14
    u[:,13]=full(voltage)
    if side=='fixed' or s.get('op'):
        p['mode']=0
    if s.get('op')=='wave':
        t=TIME-6
        mask=(t>=0)&(t<10)
        u[mask,9:13]+=np.sin(t[mask,None]*np.pi*[1,1.6,2.4,.8])*[.0005,.0004,.001,.025]
    if s.get('op') in ('high','low'):
        u[600:640,12]=.999 if s['op']=='high' else .001
        u[600:640,9]=.004
    return p,h,c,ctrl,u,voltage
