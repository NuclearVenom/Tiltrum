from bench import *
def designs(seed,n,mode='new'):
    rng=np.random.default_rng(seed); u=rng.uniform
    for rep in range(n):
        if mode=='known':
            name,robot=list({**ROBOTS,'Long boom':(5.2,.59,.30,.093,1.15,4.7,3.0,.016,1440),
                             'Short wide':(1.3,.095,.135,.042,.31,.61,2.,.011,880)}.items())[rep%8]
        elif mode=='reference':
            name='37D reference'
            robot=(2.6,.255,.138,.065,.44,2*14*.0980665,330*2*np.pi/60*.065,.011,1920)
        else:
            name='New'
            h=np.exp(u(np.log(.07),np.log(.62)))
            m=np.exp(u(np.log(.40),np.log(14)))
            r=u(.032,.115)
            robot=(m,h,h*u(.35,1.15),r,m*u(.13,.32),m*9.81*r*u(.36,1.30),
                   u(1.70,3.90),u(.008,.022),rng.choice([600,900,1440,2048]))
        dr=[D*u(.35,2.0),np.exp(u(np.log(.025),np.log(.28))),u(.009,.042),
            u(.025,.15),u(.002,.021),u(.89,1.),u(.02,.12)]
        # Fix reflected inertia per design. Express it as a fraction of mass before adding cargo.
        enc=rng.choice([0.,1.],p=[.25,.75])
        err=u(-.014,.014)
        if mode=='reference': dr[0]=.8*D; enc=1.
        for sc,scenario in enumerate(SCENARIOS):
            data=case(robot,sc,rng)
            added=dr.copy()
            added[1]*=(robot[0]+robot[4])/(data[0]+data[4]+data[8])
            more=[u(.006,.025),u(.72,.94),D*u(-1.5,1.5),u(.04,.36),u(.62,1),
                  enc,err,u(-1,1),u(.02,.34)]
            yield [name,rep,scenario,*data,*added,*more]

def sample(seed,n,mode='new'):
    a=pd.DataFrame(list(designs(seed,n,mode)),columns=['robot','design','scenario']+PARAMS)
    a.insert(0,'id',np.arange(len(a)));return a

def plain(p):
    a=p.copy()
    a[PARAMS[20:]]=0.
    a['lash']=-1.
    return a

def run(p,kind=11,k=None,sub=5,duration=10):
    if k is None and kind in (9,10): raise ValueError("Search modes require a tuning vector")
    if k is None: k=np.zeros(14)
    return pd.DataFrame(simulate(p[PARAMS].values,kind,k,sub=sub,duration=duration)[0],columns=METRICS,index=p.index)
