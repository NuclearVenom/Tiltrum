import os,csv,subprocess,concurrent.futures,time
from pathlib import Path
from worlds import source,write_batch
base=Path(os.environ['SCRATCH'])
work=base/'courses'
work.mkdir(exist_ok=True)
profiles=base/'profiles/gztest/single/approved'
keys,rows=source('inputs/gztest_motion.csv')
rows=[r for r in rows if (profiles/(r['design']+'.bin')).exists()]
header=Path('Mission.h').read_text().split('const char* header="')[1].split('"')[0]
def duration(r):
    j=int(r['id'])%12
    return 16 if j==7 else 12 if j==6 else 10
def job(p,r):
    write_batch(p,[(a,20,float(a['asym'])) for a in r],keys,5)
    return p
begin=time.monotonic()
def worker(args):
    w,secs,paths=args
    if not paths:return
    env=dict(os.environ,PROFILE_DIR=str(profiles),VALIDATE='',ROS_DOMAIN_ID=str(97+w),GZ_PARTITION=f'mobility{w}',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    with (work/f'worker{w}.log').open('a') as log:
        subprocess.run(['build/restart','5',str(secs),'0',*map(str,paths)],env=env,stderr=log,stdout=log,check=True)
alljobs=[]
workers=int(os.environ.get('GZ_WORKERS',4))
for sec in [10,12,16]:
    panel=[r for r in rows if duration(r)==sec]
    jobs=[job(work/f'b{sec}_{i:04}',panel[i:i+7]) for i in range(0,len(panel),7)]
    alljobs.extend(jobs)
    pending=[p for p in jobs if not p.with_suffix('.csv').exists()]
    print(sec,'s episodes',len(panel),'remaining batches',len(pending),flush=True)
    with concurrent.futures.ThreadPoolExecutor(workers) as pool:
        list(pool.map(worker,[(w,sec,pending[w::workers]) for w in range(workers)]))
    print('completed',sec,'elapsed',round(time.monotonic()-begin),flush=True)
texts=[line for p in alljobs for line in p.with_suffix('.csv').read_text().splitlines()]
texts.sort(key=lambda s:int(s.split(',')[0]))
assert [s.split(',')[0] for s in texts]==[a['id'] for a in rows]
Path('results/gztest_motion.csv').write_text(header+'\n'+'\n'.join(texts)+'\n')
Path('results/gztest_pose.csv').write_text('id,time,x,y,yaw,rx,ry,rh,speed,rate\n'+''.join(p.read_text() for p in sorted(work.glob('*.poses'))))
print(len(texts),'total trajectories')
