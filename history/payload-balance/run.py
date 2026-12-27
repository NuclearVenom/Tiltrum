#!/usr/bin/env python3
"""Prepare headless SDF worlds and run them using the compiled Gazebo server and two ROS nodes."""
from worlds import *
import argparse, concurrent.futures, os, subprocess, time
from pathlib import Path
HEADER='id,active,asym,success,completed,seconds,max_x,peak_deg,tail_x,tail_v,tail_deg,roll_deg,yaw_deg,side_m,gap_fraction,peak_load_m,voltage_s,spin_s,min_margin,first_alarm,alarm_s,lead_s,frames,hat2,hat5,bhat,gL,gR,max_drive,max_split,limited,common_error,true3,est3,true35,est35,true45,est45,final_offset,peak_rate,mean_weak,peak_assist,late_rmse,tail_rmse'
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('name')
    ap.add_argument('--start',type=int,default=0)
    ap.add_argument('--n',type=int,default=100)
    ap.add_argument('--sub',type=int,default=5)
    ap.add_argument('--size',type=int,default=7)
    ap.add_argument('--policies',default='4')
    ap.add_argument('--asym',type=float,default=0.)
    ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--scenarios',default='0123456')
    ap.add_argument('--trace',action='store_true')
    ap.add_argument('--fresh',action='store_true')
    ap.add_argument('--confirm',action='store_true')
    ap.add_argument('--prior',action='store_true')
    ap.add_argument('--binary',default='build/balance')
    ap.add_argument('--resume',action='store_true')
    args=ap.parse_args()
    assert args.sub in (1,2,4,5,10) and args.policies and set(args.policies) <= set('24567')
    keys,src=source('confirm.csv' if args.confirm else 'fresh.csv' if args.fresh else 'reference/fresh.csv' if args.prior else 'cases.csv')
    assert sum((args.fresh,args.prior,args.confirm,bool(args.asym)))<=1
    selected=[(row,int(mode),float(row.get("asym",args.asym))) for row in src if args.start<=int(row['design'])<args.start+args.n and str(int(row['id'])%7) in args.scenarios for mode in args.policies]
    assert len(selected)==args.n*len(args.scenarios)*len(args.policies)
    out=Path('results')/(args.name+'.csv')
    folder=Path('work')/args.name
    folder.mkdir(parents=True,exist_ok=True);out.parent.mkdir(exist_ok=True)
    batches=[]
    for first in range(0,len(selected),args.size):
        path=folder/('group%05d'%first)
        if not args.resume or not path.with_suffix('.csv').exists():
            write_batch(path,selected[first:first+args.size],keys,args.sub)
            batches.append(path)
    def worker(j):
        env=os.environ.copy()
        env['GZ_PARTITION']='tw_%s_%d_%d'%(args.name,os.getpid(),j)
        env['ROS_DOMAIN_ID']=str(13+j)
        env['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
        queue=batches[j::args.workers]
        with (folder/f'log{j}').open('w') as f:
            for start in range(0,len(queue),24):
                chunk=queue[start:start+24]
                subprocess.run([args.binary,str(args.sub),'10',str(int(args.trace)),*map(str,chunk)],env=env,stdout=f,stderr=subprocess.STDOUT,check=True)
    t=time.monotonic()
    with concurrent.futures.ThreadPoolExecutor(args.workers) as pool:
        list(pool.map(worker,range(args.workers)))
    text=''.join(f.read_text() for f in sorted(folder.glob('group*.csv')))
    assert len(text.splitlines())==len(selected)
    assert [(int(l.split(',')[0]),int(l.split(',')[1])) for l in text.splitlines()]==[(int(r['id']),m) for r,m,a in selected]
    out.write_text(HEADER+'\n'+text)
    print(out,len(selected),'cases in',round(time.monotonic()-t,2),'seconds',flush=True)
if __name__=='__main__':main()
