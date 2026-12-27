"""Use separate Gazebo server processes for calibration and each deployment mode."""
import os,subprocess,concurrent.futures,csv,time,sys
from pathlib import Path
from worlds import source,write_batch
HEADER='id,active,asym,success,completed,seconds,max_x,peak_deg,tail_x,tail_v,tail_deg,roll_deg,yaw_deg,side_m,gap_fraction,peak_load_m,voltage_s,spin_s,min_margin,first_alarm,alarm_s,lead_s,frames,hat2,hat5,bhat,gL,gR,max_drive,max_split,limited,common_error,true3,est3,true35,est35,true45,est45,final_offset,peak_rate,mean_weak,peak_assist,late_rmse,tail_rmse'
root=Path('profiles/gazebo')
work=Path('work/gz')
out=Path('results')
for p in (root,work,out):p.mkdir(parents=True,exist_ok=True)
def run(name,policy,keys,rows,ids,record=True):
    jobs=[]
    for i in range(0,len(ids),7):
        chunk=ids[i:i+7]
        f=work/f'{name}_{i:04}'
        write_batch(f,[(rows[k],policy,float(rows[k]['asym'])) for k in chunk],keys,5)
        jobs.append(f)
    def worker(j):
        env=dict(os.environ,PROFILE_DIR=str(root.resolve()),GZ_PARTITION=f'prof{os.getpid()}w{j}',
                 ROS_DOMAIN_ID=str(74+j),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        with (work/f'{name}.{j}.log').open('w') as log:
            for trace in [1,0]:
                queue=[p for p in jobs[j::4] if int(record and p in jobs[:3])==trace]
                if queue:
                    subprocess.run(['build/restart','5','10',str(trace),*queue],env=env,
                        stdout=log,stderr=subprocess.STDOUT,check=True)
    t=time.monotonic()
    with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(worker,range(4)))
    raw=''.join(f.with_suffix('.csv').read_text() for f in jobs)
    assert [int(r.split(',')[0]) for r in raw.splitlines()]==[int(rows[k]['id']) for k in ids]
    (out/f'gazebo_{name}.csv').write_text(HEADER+'\n'+raw)
    print(name,len(ids),'in',round(time.monotonic()-t,2),'seconds',flush=True)
def main():
    k,cal=source('inputs/gazebo_cal.csv')
    if any(root.glob('*.bin')):raise RuntimeError("use empty output directory for calibration")
    run('cal',4,k,cal,list(range(len(cal))))
    k,t=source('inputs/gazebo_deploy.csv')
    eligible=[i for i in range(len(t)) if (root/f'{i//7}.bin').exists()]
    assert all((root/f'{i//7}.diag').read_text().startswith('0,') for i in eligible)
    print('calibration accepted',len(eligible)//7,flush=True)
    for policy,name in enumerate(['cold','fixed','hybrid','adaptive']):
        ids=eligible if policy else list(range(len(t)))
        run(name,policy,k,t,ids)
if __name__=='__main__':main()
