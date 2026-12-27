"""Run calibration, two directional validations and fresh deployment processes."""
import sys,subprocess,os,concurrent.futures,csv,shutil,time
from pathlib import Path
from worlds import source,write_batch
HEADER='id,active,asym,success,completed,seconds,max_x,peak_deg,tail_x,tail_v,tail_deg,roll_deg,yaw_deg,side_m,gap_fraction,peak_load_m,voltage_s,spin_s,min_margin,first_alarm,alarm_s,lead_s,frames,hat2,hat5,bhat,gL,gR,max_drive,max_split,limited,common_error,true3,est3,true35,est35,true45,est45,final_offset,peak_rate,mean_weak,peak_assist,late_rmse,tail_rmse'
group,stage=sys.argv[1:3]
gz=group=='gazebo'
base=Path('profiles')/group
output=Path('results')
work=Path('work')/group
for folder in [work,base,output]:folder.mkdir(parents=True,exist_ok=True)
def result(tag):return output/f'{group}_{tag}.csv'
def launch(tag,mode,sourceTag,root,direction=None,drop=0,sub=5,limit=0):
    now=time.monotonic()
    target=result(tag)
    inputs=Path('inputs')/f'{group}_{sourceTag}.csv'
    if limit:
        short=work/'subset.csv'
        short.write_text(''.join(inputs.read_text().splitlines(keepends=True)[:1+limit*7]))
        inputs=short
    keys,rows=source(inputs)
    fit=mode in (4,5,7)
    if fit and root.exists() and any(root.iterdir()):raise ValueError('Run in a fresh experiment folder')
    root.mkdir(parents=True,exist_ok=True)
    if direction:direction.mkdir(parents=True,exist_ok=True)
    if not fit and mode!=0:rows=[r for r in rows if (root/(r['design']+'.bin')).exists()]
    if not gz:
        subprocess.run([os.environ.get('MODEL','build/model'),inputs,target,str(mode),root,direction or '-',str(drop),str(sub)],check=True)
    else:
        jobs=[]
        for i in range(0,len(rows),7):
            f=work/f'{tag}_{i:04}'
            write_batch(f,[(r,mode,float(r['asym'])) for r in rows[i:i+7]],keys,5)
            jobs.append(f)
        def worker(j):
            env=dict(os.environ,PROFILE_DIR=str(root.resolve()),VALIDATE=str(direction.resolve()) if direction else '',
                GZ_PARTITION=f'active{os.getpid()}w{j}',ROS_DOMAIN_ID=str(91+j),ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
            with (work/f'{tag}.{j}.log').open('w') as log:
                for trace in [1,0]:
                    n=2 if tag in ('active','float_deploy','lite_deploy','lite_front','lite_back') else 0
                    queue=[p for p in jobs[j::4] if int(p in jobs[:n])==trace]
                    if queue:subprocess.run(['build/restart','5','6' if direction else '10',str(trace),*queue],env=env,
                            stdout=log,stderr=subprocess.STDOUT,check=True)
        with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(worker,range(4)))
        raw=''.join(f.with_suffix('.csv').read_text() for f in jobs)
        target.write_text(HEADER+'\n'+raw)
    actual=list(csv.DictReader(target.open()))
    assert [(int(r['id']),int(r['active'])) for r in actual]==[(int(t['id']),mode) for t in rows]
    print(group,tag,len(rows),'passes',sum(int(r['success']) for r in actual),'time',round(time.monotonic()-now,1),flush=True)
def evaluate(name,mode):
    candidate=base/'active'
    root=base/name
    root.mkdir(exist_ok=False)
    for direction in ['front','back']:
        launch(name+'_'+direction,mode,direction,candidate,root/direction)
    ids=sorted(int(f.stem) for f in candidate.glob('*.bin'))
    published=root/'approved';published.mkdir()
    status=subprocess.run(['build/qualify' if gz else 'build/qualify_local',candidate,root,published],text=True,capture_output=True,
                          input=''.join(f'{i}\n' for i in ids),check=True).stdout
    result(name+'_qualification').write_text('design,front,back,approved\n'+status)
    # Failed candidates are run only as a counterfactual in simulation.
    # Their files never enter the approved directory.
    replay=work/name;replay.mkdir()
    for i in ids:
        f=f'{i}.bin';src=published/f
        if src.exists():assert src.read_bytes()==(candidate/f).read_bytes()
        shutil.copyfile(src if src.exists() else candidate/f,replay/f)
    print(group,name,'approved',len(list(published.glob('*.bin'))),flush=True)
    launch(name+'_restart',mode,'restart',replay)
    launch(name+'_deploy',mode,'deploy',replay)
    if name=='lite' and not gz:
        launch(name+'_late',mode,'deploy',replay,drop=20)
        if group=='new':launch(name+'_fine',mode,'deploy',replay,sub=10,limit=64)
if stage=='fit':
    for name,mode in [('active',4),('passive',5),('settle',7)]:launch(name,mode,'cal',base/name)
elif stage=='cold':
    launch('cold',0,'deploy',base/'default')
elif stage=='prior':
    # Reload the passive profiles with the earlier adaptive feedback.
    launch('prior',8,'deploy',base/'passive')
else:
    evaluate(stage,dict(lite=6,fixed=1,hybrid=2,float=3)[stage])
