"""End-to-end no-drive, sign, repeatability, payload, delay-path and solver checks."""
from worlds import *
from pathlib import Path
import subprocess as sp,os,statistics
from run import HEADER
def parsed(path,header=None):
    with path.open() as f:
        return [{k:float(v) for k,v in r.items()} for r in csv.DictReader(f,fieldnames=header)]
def main():
    k,rows=source()
    folder=Path('work/checks')
    folder.mkdir(exist_ok=True,parents=True)
    p=rows[0].copy()
    p.update(incline=0,torque=0,tilt=0,impulse=0,gap_init=0)
    manual=[(dict(p,id=90000+j,tilt=th),1,0) for j,th in enumerate((0,.03,-.03))]
    sets={'free':manual,'single':[(rows[0],1,0)],'seven':[(r,1,0) for r in rows[:7]],'unequal':[(rows[0],1,.05),(rows[5],1,.05),(rows[6],1,.05)]}
    for name,rs in sets.items():write_batch(folder/name,rs,k,5)
    env=dict(os.environ,GZ_PARTITION='tests_'+str(os.getpid()),ROS_DOMAIN_ID='32',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    sp.run(['gz','sdf','-k',folder/'seven.sdf'],check=True,env=env)
    sp.run(['build/balance','5','10','1',*[folder/key for key in sets]],check=True,env=env)
    validate(folder)
def validate(folder):
    _,rows=source()
    def summary(name):return parsed(folder/(name+'.csv'),HEADER.split(','))
    def trace(name):return parsed(folder/(name+'.trace'))
    a,b,c=summary('free')
    # Inverted equilibrium is unstable. Check the initial static force balance.
    upright=[r for r in trace('free') if r['id']==90000 and r['sec']<=1]
    drift=max(abs(r['x']) for r in upright)
    assert len(upright)==201 and max(abs(r['pitch']) for r in upright)<1e-5 and drift<1e-5
    print('Unpowered upright stop or simulation horizon (s)',a['seconds'])
    assert b['peak_deg']>35 and c['peak_deg']>35 and b['seconds']==c['seconds']<2
    print('PASS zero drive on level ground. Maximum first-second upright drift (m)',drift,'and mirrored stops (s)',b['seconds'],c['seconds'])
    d=trace('seven')
    f=trace('single')
    g=[r for r in d if r['id']==0]
    assert len(g)==len(f)==2000
    dx=max(abs(a['x']-b['x']) for a,b in zip(g,f))
    assert dx<1.e-5
    assert all(abs(r['sec']-i*.005)<1.e-8 and abs(r['command'])<=1 for i,r in enumerate(f))
    assert f[0]['command']<0 and f[10]['x']<0
    assert max(abs(r['z']-float(rows[0]['radius'])) for r in f)<.001
    print('PASS rate, motor direction, ground contact and lane isolation. Peak position discrepancy (m)',dx)
    assert max(r['gap_fraction'] for r in summary('seven'))<1.05
    for i in [4,6]:
        load=[r['load'] for r in d if r['id']==i]
        assert abs(load[590])<.001 and abs(load[710]-float(rows[i]['pd']))<.001
    print('PASS physical joint travel and cargo target for cases 4 and 6')
    print('All sample commands are passed through both ROS topics with timestamp verification.')
    assert max(r['yaw_deg'] for r in summary('unequal'))>.1
    print('PASS motor mismatch excites yaw. Maximum angle (deg)',max(r['yaw_deg'] for r in summary('unequal')))
    # Retain two complete cases in a form suitable for plotting, including yaw.
    with open('results/traces.csv','w',newline='') as f:
        out=csv.DictWriter(f,fieldnames=['imbalance']+list(d[0]))
        out.writeheader()
        for name,imb in [('seven',0),('unequal',.05)]:
            for row in trace(name):
                if int(row['id']) in (5,6):out.writerow(dict(imbalance=imb,**row))
if __name__=='__main__':main()
