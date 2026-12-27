"""Compile audited data, per-robot details and emulator records into offline HTML."""
import csv,json,struct,math
from pathlib import Path
results=Path('results')
data=json.loads((results/'audit.json').read_text())
def rows(path):
    with open(path) as f:yield from csv.DictReader(f)
for group,study in data['groups'].items():
    robots=[]
    for p in rows('inputs/'+group+'_cal.csv'):
        robots.append([round(float(p['mass']),3),round(float(p['height'])*1000),round(float(p['radius'])*1000,1),round(math.degrees(float(p['lash'])),2),None,None,{}])
    for c in rows(results/'calibrations.csv'):
        if c['group']!=group or c['method']!='active': continue
        i=int(c['design'])
        robots[i][4]=c['status']
        if c['status']=='fitted':
            robots[i][5]=struct.unpack('<4f',(Path('profiles')/group/'active'/f'{i}.bin').read_bytes())
    for mode in study['modes']:
        name=f'{group}_{mode}_'
        for r in rows(results/(name+'qualification.csv')):
            idx=int(r['design'])
            robots[idx][6][mode]=[r['front']+r['back'],'','']
        for kind,k in [('restart',1),('deploy',2)]:
            for r in rows(results/(name+kind+'.csv')):
                i=int(r['id'])//7
                robots[i][6][mode][k]+=r['success'] if r['completed']=='1' else 'x'
    study['robots']=robots
records=list(rows(results/'robot32.csv'))
data['diag']={}
for mode,key in [('6','lite'),('3','float'),('2','hybrid'),('1','fixed')]:
    tests=[r for r in records if r['mode']==mode]
    assert len(tests)==35 and len({(r['gap_init'],r['seed']) for r in tests})==35
    data['diag'][key]=[sum(int(r['success']) for r in tests[i:i+7]) for i in range(0,35,7)]
data['timings']={}
for key in ['commission','cal','adaptive','compact','lite','native']:
    report=json.loads((results/f'avr_{key}.json').read_text())
    assert not report['discrepantOutputs'] and report['maxAbsError']==0
    if key!='native':
        line=next(l for l in (results/'uno.txt').read_text().splitlines() if l.endswith('/'+key+'.elf'))
        text,init,bss=map(int,line.split()[:3])
        report.update(flash=text+init,ram=init+bss)
    data['timings'][key]=report
html=Path('report/template.html').read_text().replace('/*DATA*/',json.dumps(data,separators=(',',':'),allow_nan=False))
Path('active-report.html').write_text(html)
