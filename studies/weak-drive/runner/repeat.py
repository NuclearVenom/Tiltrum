"""Exploratory, same-chassis sensitivity check after observing gzweak design 11."""
from worlds import write_batch,source
from pathlib import Path
import os,sys,csv,random,subprocess,concurrent.futures
k,original=source('inputs/gzweak_cal.csv')
d=Path(os.environ['CHECK_DIR']);results=Path('results');results.mkdir(exist_ok=True)
rng=random.Random(27391723)
# Hold fixed posture and motor characteristics. Resample only the random noise seed and initial clearance.
samples=[dict(original[11],id=str(7*j),design=str(j),gap_init=str(rng.uniform(-1,1)),seed=str(rng.randint(1,2**32-1))) for j in range(28)]
def save(path,rows):
    with path.open('w') as f:
        writer=csv.DictWriter(f,list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)
save(results/'repeat_inputs.csv',samples)
def run(item):
    name,mode=item
    p=d/name;p.mkdir()
    cases=[original[7:14]]+[samples[j:j+7] for j in range(0,len(samples),7)]
    files=[]
    for j,case in enumerate(cases):
        prefix=p/('batch'+str(j));files.append(prefix)
        write_batch(prefix,[(r,mode,float(r['asym'])) for r in case],k,5)
    for j,batches in enumerate([files[:1],files[1:]]):
        savepath=p/str(j);savepath.mkdir()
        env=dict(os.environ,PROFILE_DIR=str(savepath),VALIDATE='',GZ_PARTITION='repeat'+name,ROS_DOMAIN_ID=str(106+mode),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        subprocess.run(['build/restart','5','10',str(1-j),*batches],env=env,check=True)
    with files[0].with_suffix('.trace').open() as f:
        trace=[r for r in csv.DictReader(f) if r['id']=='77']
    save(results/('repeat_'+name+'_trace.csv'),trace)
    fields='id active asym success completed seconds max_x peak_deg tail_x tail_v tail_deg roll_deg yaw_deg'.split()
    rows=[]
    for j,b in enumerate(files):
        with b.with_suffix('.csv').open() as f:
            for parts in csv.reader(f):
                if j==0 and parts[0]!='77':continue
                r=dict(zip(fields,parts))
                key=p/str(int(j!=0))/str(int(parts[0])//7)
                for suffix in ('rescue','trip'):
                    path=key.with_suffix('.'+suffix)
                    r[suffix+'_s']=float(path.read_text().split()[0])*.005 if path.exists() else ''
                r['candidate']=int(key.with_suffix('.bin').exists())
                r['type']='sensitivity' if j else 'reproduction'
                rows.append(r)
    save(results/('repeat_'+name+'.csv'),rows)
    print(name,rows[0]['seconds'],'sensitivity stops',sum(int(r['completed'])==0 for r in rows[1:]),flush=True)
with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(run,[('single',9),('legacy',8),('four',4)]))
