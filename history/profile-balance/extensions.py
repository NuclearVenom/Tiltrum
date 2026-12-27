"""Secondary experiments. Retain the primary calibration failures in the main analysis."""
from pathlib import Path
import csv,subprocess,random,os
def table(file):
    with open('inputs/'+file+'.csv') as f:return list(csv.DictReader(f))
def write(file,rows):
    with open('inputs/'+file+'.csv','w') as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n')
        w.writeheader(); w.writerows(rows)
def generate(group):
    cal=table(group+'_cal')
    deploy=table(group+'_deploy')
    root=Path('profiles',group)
    rejected={p['design'] for p in cal if not (root/(p['design']+'.bin')).exists()}
    rng=random.Random(1306221)
    match=[]; retry=[]
    for row in cal:
        # A fresh sensor-noise sequence, new backlash position, opposite lean.
        new=dict(row,tilt=str(-float(row['tilt'])),seed=str(rng.randint(1,2**32-1)),
                 gap_init=str(rng.uniform(-1,1)))
        match.append(dict(new,scenario='Original configuration'))
        if row['design'] in rejected:retry.append(new)
    prefix='' if group=='fast' else group+'_'
    write(prefix+'restart_deploy',match)
    write(prefix+'retry_cal',retry)
    write(prefix+'retry_deploy',[r for r in deploy if r['design'] in rejected])
if __name__=='__main__':
    generate('fast')
    for op,group in [('deploy','restart'),('cal','retry'),('deploy','retry')]:
        subprocess.run(['build/fast-run',op,group],check=True,env=dict(os.environ,OMP_NUM_THREADS='1'))
