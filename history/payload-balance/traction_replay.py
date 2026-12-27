"""Record full runs with production commands for the AVR replay.
All recordings come from exactly the same 1 ms simulator as the scored runs.
"""
from worlds import *
from pathlib import Path
import gzip,subprocess,os
def main():
    folder=Path('work/traction_replay')
    folder.mkdir(parents=True,exist_ok=True)
    keys,fresh=source('confirm.csv')
    groups=[]
    for j in range(3):
        prefix=folder/f'design{j}'
        rows=[(r,7,float(r['asym'])) for r in fresh[7*j:7*(j+1)]]
        write_batch(prefix,rows,keys,5)
        groups.append(prefix)
    env=dict(os.environ,GZ_PARTITION='replay_'+str(os.getpid()),ROS_DOMAIN_ID='47',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    subprocess.run(['build/traction','5','10','1',*groups],check=True,env=env)
    traces=[p.with_suffix('.trace') for p in groups]
    subprocess.run(['python3','avr/extract.py',*traces],check=True)
    with gzip.open('results/traction_traces.csv.gz','wt') as f:
        for j,trace in enumerate(traces):
            with trace.open() as sourcefile:
                if j: next(sourcefile)
                f.writelines(sourcefile)
    if Path('results/confirm_new.csv').exists():
        saved=Path('results/confirm_new.csv').read_text().splitlines()[1:22]
        assert saved==''.join(p.with_suffix('.csv').read_text() for p in groups).splitlines()
    print('Recorded the first 21 confirmation cases.')
if __name__=='__main__': main()
