from population import generate
from generate import releases
from pathlib import Path
import csv,random,math,sys
def read(name):
    with Path('inputs',name+'.csv').open() as f:return list(csv.DictReader(f))
def save(name,rows):
    with Path('inputs',name+'.csv').open('w') as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
# Deliberately include a high proportion of weak drives. Stratum is for scoring only.
spec={'learn':(6558901,2048,896),'test':(7645202,1536,512),'gztest':(4823754,48,24)}
def make(group):
    seed,n,nweak=spec[group]
    generate(group,seed,n)
    rng=random.Random(seed+103)
    cal=read(group+'_cal'); old=read(group+'_deploy')
    stairs=[];mission=[]
    for i,a in enumerate(cal):
        def f(key):return float(a[key])
        mass=f('mass')+f('wheels')
        weak=i>=n-nweak
        torque=f('mass')*9.81*f('radius')*rng.uniform(.36,.52) if weak else f('torque')
        a.update(torque=torque,id=32*i,robot=('weak' if weak else 'standard'))
        batch=old[7*i:7*i+7]
        for j,r in enumerate(batch):
            r.update(robot=a['robot'],id=i*32+16+j,torque=torque*(.68 if j==6 else 1.))
            mission.append(r)
        # A second, independent draw of release conditions held fixed along each sweep.
        env=[]
        sign=rng.choice([-1,1])
        for j,desc in enumerate(['Low','High','Offset','Moving']):
            direction=sign if j%2==0 else -sign
            offset=direction*f('height')*rng.uniform(.14,.30) if j>=2 else 0.
            r=dict(a,scenario=desc,ph=f('height')*[.55,1.85,1.18,1.18][j],
              pd=offset,shift=int(j==3),voltage=rng.uniform(.82,.99),grip=rng.uniform(.48,.95),
              tilt=math.radians(direction*rng.uniform(1,7)),seed=rng.randint(1,2**32-1),
              gap_init=rng.uniform(-1,1),rolling=rng.uniform(.006,.025),incline=math.radians(rng.uniform(-1.5,1.5)),
              edge=rng.uniform(.04,.36),patch=rng.uniform(.62,1.))
            env.append(r)
        for k in range(1,5):
            for j,r in enumerate(env):
                load=mass*k/5
                stairs.append(dict(r,id=i*32+4*(k-1)+j,payload=load,rotor=f('rotor')*mass/(mass+load)))
    save(group+'_cal',cal);releases(group,seed+7)
    save(group+'_stairs',stairs);save(group+'_deploy',mission)
if __name__=='__main__':
    for name in sys.argv[1:]:make(name)
