import csv,numpy as np,re
from pathlib import Path
r=list(csv.DictReader(open('results/tuning.csv')))
assert len(r)==597
lines=Path('src/Tuned.inc').read_text().splitlines()[1:]
for i,l in zip(range(11,14),lines):
    q=[v for v in r if int(v['method'])==i and int(v['n'])==1344]
    assert len(q)==8
    vals=np.array([float(x[:-1]) for x in l.split('{')[1].split('}')[0].split(',')],dtype='f')
    assert any(np.array_equal(np.array([float(z[k]) for k in 'p d v x i act alpha lambda p0 power mix'.split()],dtype='f'),vals) and z['objective']==max(q,key=lambda s:float(s['objective']))['objective'] for z in q)
    print(i,max(int(z['passes']) for z in q),"/ 1344 dev passes")
