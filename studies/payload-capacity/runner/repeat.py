"""Post hoc repeatability on the exact predicted mass. No model selection here."""
from worlds import source,write_batch
import os,csv,sys,math,random,subprocess,concurrent.futures
from pathlib import Path
group=sys.argv[1]
if sys.argv[2]=='make':
    from panels import read,save
    cal=read(group+'_cal')
    cases=[];rng=random.Random(417281 if group=='test' else 802620)
    caps=list(csv.DictReader(open('results/'+group+'_capacity.csv')))
    for spec in caps:
        i=int(spec['design']);a=cal[i];h=float(a['height'])
        M=float(a['mass'])+float(a['wheels'])
        for j in range(8):
            k=j//4
            frac=int(spec['shifting' if k else 'centered'])/100
            if not frac:continue
            sign=1 if j%4<2 else -1
            d=rng.choice([-1,1])*h*rng.uniform(.14,.30) if k else 0.
            z=h*[.55,1.85,1.18,1.18][k*2+j%2]
            r=dict(a,id=32*i+j,scenario=['Low','High','Offset','Moving'][k*2+j%2],
                payload=M*frac,ph=z,pd=d,shift=int(k and j%2),rotor=float(a['rotor'])/(1+frac),
                grip=rng.uniform(.48,.95),tilt=sign*math.radians(rng.uniform(1,7)),
                voltage=rng.uniform(.82,.99),seed=rng.randint(1,2**32-1),gap_init=rng.uniform(-1,1),
                rolling=rng.uniform(.006,.025),incline=math.radians(rng.uniform(-1.5,1.5)),
                edge=rng.uniform(.04,.36),patch=rng.uniform(.62,1.))
            cases.append(r)
    save(group+'_extra',cases)
else:
    # Separate ROS domains so this diagnostic can overlap the main sweeps.
    path=Path('inputs/gztest_extra.csv')
    keys,rows=source(path)
    scratch=Path(os.environ['SCRATCH'])
    batch=[]
    for i in range(0,len(rows),7):
        p=scratch/f'job{i}'
        write_batch(p,[(r,10,float(r['asym'])) for r in rows[i:i+7]],keys,5);batch.append(p)
    def run(j):
        env=dict(os.environ,GZ_PARTITION='capacity_extra'+str(j),ROS_DOMAIN_ID=str(112+j),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        subprocess.run(['build/restart','5','10','0',*batch[j::3]],env=env,check=True)
    with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(run,range(3)))
    head=open('run.py').read().split("HEADER='")[1].split("'")[0]
    Path('results/gztest_extra.csv').write_text(head+'\n'+''.join(p.with_suffix('.csv').read_text() for p in batch))
