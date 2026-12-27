"""Post-hoc paired 3D sensitivity study of one failed, approved robot."""
import csv,subprocess,random,os
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from worlds import source,write_batch
keys,rows=source('inputs/gazebo_restart.csv')
p=next(r for r in rows if int(r['design'])==32)
root=Path('work/diagnose')
root.mkdir(parents=True,exist_ok=True)
rng=random.Random(563123)
seeds=[int(p['seed'])]+[rng.randint(1,2**32-1) for _ in range(6)]
gaps=[float(p['gap_init']),-.95,-.45,0,.95]
def replay(mode):
    paths=[]
    for j,gap in enumerate(gaps):
        path=root/(str(mode)+'_'+str(j))
        write_batch(path,[(dict(p,seed=seed,gap_init=gap),mode,float(p['asym'])) for seed in seeds],keys,5)
        paths.append(path)
    env=dict(os.environ,PROFILE_DIR=str(Path('profiles/gazebo/active').resolve()),VALIDATE='',
           GZ_PARTITION='robot32_'+str(mode),ROS_DOMAIN_ID=str(110+mode),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    subprocess.run(['build/restart','5','10','0',*paths],env=env,check=True)
    records=[]
    for gap,path in zip(gaps,paths):
        with path.with_suffix('.csv').open() as f:
            for seed,r in zip(seeds,csv.reader(f),strict=True):
                assert int(r[0])==224 and int(r[1])==mode
                records.append([32,mode,gap,seed,*r[3:11],r[19]])
    return records
with ThreadPoolExecutor(3) as workers:tests=list(workers.map(replay,[6,3,2,1]))
with open('results/robot32.csv','w') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('design mode gap_init seed success completed seconds max_x peak_deg tail_x tail_v tail_deg first_alarm'.split())
    for rows in tests:
        assert len(rows)==35
        w.writerows(rows)
