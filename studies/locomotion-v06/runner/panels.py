"""Independent chassis, shared draws within chassis, cases indexed by 60*design + 12*load + route."""
from population import generate
from generate import releases
from pathlib import Path
import csv,random,math,sys
spec={'dev':(10519311,96,32),'test':(31897843,320,96),'gztest':(64127563,20,6)}
routes=['Forward','Reverse','Brake','Pivot90','Pivot180','Bend','Circle','Eight','Uphill','Downhill','Bump','Threshold']
loads=['Empty','Low','High','Offset','Sliding']
def read(name):
    with Path('inputs',name+'.csv').open() as f:return list(csv.DictReader(f))
def save(name,rows):
    with Path('inputs',name+'.csv').open('w') as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def make(group):
    seed,n,nweak=spec[group]
    generate(group,seed,n)
    rng=random.Random(seed+155)
    cal=read(group+'_cal')
    jobs=[];u=rng.uniform
    for i,a in enumerate(cal):
        def f(k):return float(a[k])
        mass=f('mass')+f('wheels')
        weak=i>=n-nweak
        if weak:a['torque']=f('mass')*9.81*f('radius')*u(.36,.52)
        a.update(id=32*i,robot=('weak' if weak else 'standard'))
        center=u(.20,.55);off=u(.15,.35)
        h=f('height');d=rng.choice([-1,1])*h*u(.12,.25)
        slope=u(1.5,4)
        configs=[]
        for j in range(12):
            configs.append(dict(voltage=u(.83,.99),grip=u(.48,.95),rolling=u(.006,.025),
                incline=math.radians(slope if j==8 else -slope if j==9 else 0),
                tilt=math.radians(rng.choice([-1,1])*u(1,4)),seed=rng.randint(1,2**32-1),
                edge=u(.15,.6),patch=u(.65,1.),gap_init=u(-1,1)))
        for k,load in enumerate(loads):
            ratio=[0,center,center,off,off][k]
            for j,tag in enumerate(routes):
                a2=dict(a,scenario=tag,id=60*i+k*12+j,payload=mass*ratio,ph=h*[1,.65,1.75,1.15,1.15][k],
                        pd=d if k>=3 else 0,shift=int(k==4),rotor=f('rotor')/(1+ratio),**configs[j])
                jobs.append(a2)
    save(group+'_cal',cal);releases(group,seed+7);save(group+'_motion',jobs)
    for k in ['restart','deploy']:Path('inputs',group+'_'+k+'.csv').unlink()
if __name__=='__main__':
    for name in sys.argv[1:]:make(name)
