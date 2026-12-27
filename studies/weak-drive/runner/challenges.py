from population import generate
from generate import releases
from pathlib import Path
import csv, random, sys
def weak(name,seed,n,lo=.36,hi=.52):
    generate(name,seed,n)
    rng=random.Random(seed+1)
    k=[rng.uniform(lo,hi) for i in range(n)]
    for panel in ['cal','deploy']:
        path=Path('inputs')/(name+'_'+panel+'.csv')
        rows=list(csv.DictReader(path.open()))
        for r in rows:
            r['torque']=float(r['mass'])*float(r['radius'])*9.81*k[int(r['design'])]*(.68 if r['scenario']=='Combined stress' else 1)
        with path.open('w') as f:
            w=csv.DictWriter(f,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
    releases(name,seed+2)
if __name__=='__main__':
    if 'dev' in sys.argv:weak('weakdev',932510,192)
    if 'test' in sys.argv:
        generate('fresh',6151406,1024)
        releases('fresh',6151407)
        weak('weak',5647923,512)
        weak('gzweak',7043698,48)
        # Beyond the original torque range, deliberately insufficient authority.
        for name,seed,n in [('fault',5685811,128),('gzfault',6924033,16)]:
            weak(name,seed,n,.05,.20)
