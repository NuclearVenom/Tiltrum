"""Build the self-contained interactive offline report from the scored rows."""
from analysis import load,get,panel,modes,R
from pathlib import Path
import json,sys
from export import read
preview='--preview' in sys.argv
groups=['fast'] if preview else ['fast','gazebo']
data={k:load(R/(k+'.csv')) for k in ('summary','comparisons')}
data['machines']={}
for group in groups:
    label='retry' if group=='fast' else 'gazebo_retry'
    first=get(group);second=get(group,'retry');same=get(group,'restart')
    specs=panel(group+'_cal')
    robots=[]
    for r in load(R/'calibrations.csv'):
        if r['group']!=group:continue
        i=int(r['design']);key=i*7;p=specs[key]
        source=group if key in first[1] else label if key in second[1] else None
        run=second if source==label else first
        passes=[''.join(str(int(run[k][key+sc]['success'])) for sc in range(7)) if key in run[k] else None for k in range(4)]
        robots.append([i,r['status'],read(source,i) if source else None,passes,
            *[float(p[v]) for v in ('mass','radius','height')],source==label])
    data['machines'][group]=robots
data['timing']={}
for name in ['cal','fixed','hybrid','adaptive']:
    f=R/f'avr_{name}.json'
    if preview and not f.exists():continue
    t=json.loads(f.read_text())
    size=next(line.split() for line in (R/'uno.txt').read_text().splitlines() if line.endswith('/'+name+'.elf'))
    t.update(flash=int(size[0])+int(size[1]),ram=int(size[1])+int(size[2]))
    data['timing'][name]=t
if not preview:
    assert len(data['timing'])==4 and all(t['discrepantOutputs']==0 for t in data['timing'].values())
html=Path('report/template.html').read_text().replace('/*DATA*/',json.dumps(data,separators=(',',':'),allow_nan=False))
Path('work/preview.html' if preview else 'restart-report.html').write_text(html)
