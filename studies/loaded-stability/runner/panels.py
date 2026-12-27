from population import generate
from generate import releases
from pathlib import Path
import csv,random,math,sys
def read(name):
    with Path('inputs',name+'.csv').open() as f:return list(csv.DictReader(f))
def save(name,rows):
    with Path('inputs',name+'.csv').open('w') as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
spec={'dev':(71342985,2048,896),'test':(91677243,1536,512),'gztest':(31399276,48,24)}
def make(group):
    seed,n,nweak=spec[group]
    generate(group,seed,n)
    rng=random.Random(seed+103)
    cal=read(group+'_cal')
    tables={k:[] for k in ('plus','minus','driveA','driveB')}
    u=rng.uniform
    for i,a in enumerate(cal):
        def f(key):return float(a[key])
        mass=f('mass')+f('wheels')
        weak=i>=n-nweak
        tq=f('mass')*9.81*f('radius')*u(.36,.52) if weak else f('torque')
        a.update(torque=tq,id=32*i,robot=('weak' if weak else 'standard'))
        mid=u(.15,.8);off=u(.15,.8)
        for j,desc in enumerate(['Low','High','Offset','Moving']):
            ratio=mid if j<2 else off
            h=f('height')
            z=h*(u(.45,.95) if j==0 else u(1.55,2.15) if j==1 else u(.55,1.85))
            d=rng.choice([-1,1])*h*u(.1,.3) if j>=2 else 0
            p=dict(a,scenario=desc,ph=z,pd=d,shift=int(j==3),payload=mass*ratio,rotor=f('rotor')/(1+ratio))
            sign=rng.choice([-1,1])
            for k,tag in enumerate(tables):
                check=k<2
                angle=(1 if k%2==0 else -1)*(3.5 if check else sign*u(1,7))
                r=dict(p,id=i*32+4*k+j,tilt=math.radians(angle),seed=rng.randint(1,2**32-1),gap_init=u(-1,1))
                if not check:r.update(voltage=u(.82,.99),grip=u(.48,.95),rolling=u(.006,.025),
                  incline=math.radians(u(-1.5,1.5)),edge=u(.04,.36),patch=u(.62,1.))
                tables[tag].append(r)
    save(group+'_cal',cal);releases(group,seed+7)
    for name,data in tables.items():save(group+'_'+name,data)
    for name in ['deploy','restart']:Path(f'inputs/{group}_{name}.csv').unlink()
if __name__=='__main__':
    for name in sys.argv[1:]:make(name)
