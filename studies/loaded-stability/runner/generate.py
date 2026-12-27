from population import generate
from pathlib import Path
import sys,math,csv,random
def releases(group,seed):
    rng=random.Random(seed)
    root=Path('inputs')
    rows=list(csv.DictReader((root/(group+'_cal.csv')).open()))
    for name,sign in [('front',1),('back',-1),('restart',0)]:
        test=[]
        for p in rows:
            angle=sign*math.radians(3.5) if sign else -float(p['tilt'])
            test.append(dict(p,scenario=name,tilt=angle,seed=rng.randint(1,2**32-1),gap_init=rng.uniform(-1,1)))
        with (root/f'{group}_{name}.csv').open('w') as f:
            w=csv.DictWriter(f,list(rows[0]),lineterminator='\n')
            w.writeheader();w.writerows(test)
if __name__=='__main__':
    for tag in sys.argv[1:]:
        seed,n={'dev':(3687502,192),'reduced':(49236581,1024),'gazebo':(72839413,48)}[tag]
        Path('inputs').mkdir(exist_ok=True)
        generate(tag,seed,n)
        releases(tag,seed+1)
