"""One reset per trace. Forward the original decimal strings without rounding."""
import csv,sys
from pathlib import Path
folder=Path(__file__).resolve().parent/'results'
folder.mkdir(exist_ok=True)
keys='filtered gyro speed odom gyro_z encoder_yaw left right bhat margin pressure warning'.split()
for filename in sys.argv[1:]:
    samples={}
    for r in csv.DictReader(open(filename)):
        if r['active']=='2':samples.setdefault(r['id'],[]).append([r[k] for k in keys])
    for i,s in samples.items():
        with open(folder/('replay_'+i+'.csv'),'w') as f:
            w=csv.writer(f,lineterminator='\n')
            w.writerow(keys)
            w.writerows(s)
