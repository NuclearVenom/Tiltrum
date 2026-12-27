"""Post hoc checks on where deployment risk moved when coverage changed."""
from analyze import *
import json,subprocess
def cohorts():
    sets=read('results/by_design.csv')
    out=[]
    for g in groups:
        if g.endswith('fault'):continue
        for other in ['legacy','four']:
            lookup={m:{int(d['design']):d for d in sets if d['panel']==g and d['method']==m} for m in ('single',other)}
            if not lookup['single']:continue
            def flag(m,k):return {i for i,r in lookup[m].items() if int(r[k])}
            a=flag('single','qualified');b=flag(other,'qualified')
            rescued=flag('single','switch')
            previously_stopped=flag(other,'stop')
            for selection,ids,who in [
                    ('jointly_qualified',a&b,('single',other)),
                    ('only_guarded',a-b,('single',)),
                    ('only_comparator',b-a,(other,)),
                    ('switched_and_qualified',a&rescued,('single',)),
                    ('previous_stop_now_qualified',a&previously_stopped,('single',))]:
                for m in who:
                    accepted=[lookup[m][i] for i in ids]
                    n=len(ids)*7
                    for field in ('deployed_passes','deployment_stops'):
                        total=sum(int(x[field]) for x in accepted)
                        out.append(dict(panel=g,comparison=other,selection=selection,method=m,endpoint=field,designs=len(ids),tests=n,total=total,pct=round(total*100/n,4) if n else ''))
    write('cohorts',out)
def traces():
    cases=read(R/'safety_events.csv')
    old=next(t['design'] for t in cases if t['panel']=='fresh' and int(t['previous_stop']) and int(t['qualified']))
    bad=next(t['design'] for t in cases if t['panel']=='fault' and int(t['guarded_stop']) and int(t['tripped']))
    subprocess.run(['g++','-std=c++17','-O3','-ffp-contract=off','-fopenmp','fast/trace.cpp','-o','build/trace'],check=True)
    with (R/'trace.csv').open('w') as f:subprocess.run(['build/trace',old,bad],check=True,stdout=f)
    for g,idx in [('fresh',old),('fault',bad)]:
        for m in ['legacy','single']:
            z=next(x for x in read(R/'by_design.csv') if x['panel']==g and x['design']==idx and x['method']==m)
            seq=[x for x in read(R/'trace.csv') if x['panel']==g and x['method']==m]
            src=next(x for x in read(R/(g+'_'+m+'_fit.csv')) if int(x['id'])==7*int(idx))
            assert abs(float(src['seconds'])-.005*len(seq))<1e-6
            for k,q in [('switch_s','switched'),('trip_s','tripped')]:
                t=next((x['seconds'] for x in seq if int(x[q])),'')
                assert t==z[k],(t,z[k])
def hardware():
    builds={}
    for f in ('uno','examples'):
        for l in (R/(f+'.txt')).read_text().splitlines()[1:]:
            s=l.split()
            if not s:continue
            name=Path(s[-1]).stem
            builds[name]=(int(s[0])+int(s[1]),int(s[1])+int(s[2]))
    hw=[]
    for build in ['single','onefit','commission1','exampleCommission','exampleBalance']:
        f,r=builds[build]
        assert f<=32256 and r<2048
        d=dict(build=build,flash=f,free_flash=32256-f,static_sram=r)
        keys=['samples','objectBytes','stackObserved','setupStackObserved','medianUs','p99Us','maxUs','maxAbsError']
        if not build.startswith('example'):
            z=json.loads((R/('avr_'+build+'.json')).read_text())
            assert z['discrepantOutputs']==0 and z['maxUs']<5000 and z['maxAbsError']==0
            assert max(z['stackObserved'],z['setupStackObserved'])+r<2048
            d.update({k:z[k] for k in keys})
        hw.append(d)
    write('hardware',hw)
if __name__=='__main__':
    cohorts();hardware()
    if any(t['panel']=='fault' for t in read(R/'summary.csv')):traces()
def stage_safety():
    stages=[]
    for g in groups:
        for m in methods:
            prefix=g+'_'+m+'_'
            stop=0
            for k in (['fit'] if g.endswith('fault') else ['fit','front','back','restart','deploy']):
                t=read(R/(prefix+k+'.csv'))
                if k in ('restart','deploy'):
                    accepted={int(r['design']) for r in read(R/(prefix+'qualification.csv')) if int(r['approved'])}
                    t=[row for row in t if int(row['id'])//7 in accepted]
                ids=[int(x['id'])//7 for x in t if x['completed']=='0']
                stages.append(dict(panel=g,method=m,stage=k,attempts=len(t),physical_stops=len(ids),designs_affected=len(set(ids)),stops_pct=round(len(ids)/len(t)*100,4)))
    write('stage_stops',stages)
if __name__=='__main__' and len(read(R/'summary.csv'))==21:stage_safety()
