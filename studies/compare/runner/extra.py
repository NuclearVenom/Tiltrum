"""Sanity checks, descriptive diagnostic breakdowns and memory report."""
from pathlib import Path
import json,csv,sys
from collections import Counter
import numpy as np
def read(path):
    with open(path) as f:return list(csv.DictReader(f))
def save(name,rows):
    with open('results/'+name+'.csv','w') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
def sizes(path):
    out={}
    for line in Path(path).read_text().splitlines()[1:]:
        a,b,c,_,_,f=line.split()
        out[Path(f).stem]=(int(a)+int(b),int(b)+int(c))
    return out
m=[]
for name,(flash,ram) in sizes('results/uno.txt').items():
    if name.startswith('example'):continue
    j=json.load(open('results/avr_'+name+'.json'))
    assert not j['discrepantOutputs'] and j['maxAbsError']==0 and j['maxUs']<5000 and flash<=32256 and ram<=2048
    m.append(dict(build=name,flash_bytes=flash,static_ram_bytes=ram,**{k:j[k] for k in ['objectBytes','samples','medianUs','p99Us','maxUs','stackObserved','setupStackObserved','maxAbsError']},worst_slack_us=5000-j['maxUs']))
assert len(m)==9
save('hardware',m)
for k,(f,s) in sizes('results/examples.txt').items():assert f<=32256 and s<=2048
fingerprints=set()
for tag in ['dev','reduced','gazebo']:
    arms=read('inputs/'+tag+'_cal.csv')
    for p in arms:
        key=tuple(p[x] for x in ['mass','height','gyration','radius','torque','free_speed'])
        assert key not in fingerprints
        fingerprints.add(key)
print('Distinct chassis across three panels',len(fingerprints))
for g in sys.argv[1:] or ['reduced','gazebo']:
    table=read('results/'+g+'_profiles.csv')
    inputs=read('inputs/'+g+'_cal.csv')
    rows=[];extra=[]
    for method in ['single','four']:
        fits=[p for p in table if p['method']==method]
        score=read('results/'+g+'_'+method+'_fit.csv')
        D=Counter(p['fit_status'] for p in fits)
        statuses=['fit','stop','incomplete','unsafe','unsettled','excitation','drift']
        assert D['stop']==sum(int(p['completed'])==0 for p in score)
        rows.append(dict(method=method,n=len(inputs),**{k:D[k] for k in statuses},failed_release=sum(int(p['approved'])==0 and p['fit_status']=='fit' for p in fits)))
        for i,p in enumerate(fits):
            v=inputs[i]
            tq=float(v['torque'])/float(v['radius'])/float(v['mass'])/9.81
            extra.append(dict(method=method,design=i,accepted=p['approved'],status=p['fit_status'],height_m=v['height'],nominal_force_per_body_weight=tq,lean_deg=np.degrees(float(v['tilt'])),peak_deg=score[i]['peak_deg'],max_x=score[i]['max_x'],seconds=score[i]['seconds']))
    save(g+'_fit_summary',rows);save(g+'_diagnostics',extra)
    print(g,rows)
    for val in [True,False]:
        ix=[p for p in extra if p['method']=='single' and (p['status']=='stop')==val]
        if ix:print('single','stop' if val else 'completed',len(ix),'median height and force per weight',*[round(float(np.median([float(p[k]) for p in ix])),4) for k in ['height_m','nominal_force_per_body_weight']])
