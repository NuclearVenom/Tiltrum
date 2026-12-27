"""Audit physical outcomes and immutable handoffs, then compare paired designs."""
from pathlib import Path
import csv,sys,struct,tarfile,gzip,io,math
import numpy as np
R=Path('results')
methods=['legacy','single','four']
groups=['reduced','gazebo','fresh','weak','gzweak','fault','gzfault']
def read(p):
    with open(p) as f:return list(csv.DictReader(f))
def write(name,rows):
    with (R/(name+'.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader();w.writerows(rows)
def audit(trials,seconds):
    for t in trials:
        end=int(t['completed'])
        bad=float(t['peak_deg'])>35 or float(t['max_x'])>3 or float(t.get('roll_deg',0))>35
        assert bad==(not end),t
        if end:assert float(t['seconds'])==seconds
        valid=end and float(t['max_x'])<=.75 and float(t['tail_x'])<=.10 and float(t['tail_v'])<=.06 and float(t['tail_deg'])<=2
        assert bool(int(t['success']))==bool(valid),t
        assert float(t.get('max_drive',1))<=1
def files(group):
    with tarfile.open(fileobj=io.BytesIO(gzip.decompress(Path(group+'_profiles.tar.gz').read_bytes())),mode='r:') as tar:
        return {f.name.split('/',2)[2]:tar.extractfile(f).read() for f in tar if f.isfile()}
def interval(values):
    v=np.asarray(values,float);rng=np.random.default_rng(895106)
    test=np.concatenate([v[rng.integers(len(v),size=(500,len(v)))].mean(axis=1) for i in range(20)])
    return [round(x*100,5) for x in (v.mean(),*np.percentile(test,[2.5,97.5]))]
def main(panels):
    scores=[];outcomes=[];diffs=[];scenarios=[];fails=[];logs=[];seen=set()
    for g in ['dev','weakdev']+panels:
        data=read('inputs/'+g+'_cal.csv')
        n=len(data)
        for i,t in enumerate(data):
            assert int(t['design'])==i and int(t['id'])==7*i
            k=tuple(t[x] for x in ('mass','height','radius','torque','lag','free_speed'))
            assert k not in seen
            seen.add(k)
        if g in ('dev','weakdev'):continue
        z=files(g)
        fault=g.endswith('fault'); reg=g in ('reduced','gazebo')
        outcomes_by_method={}
        for method in methods:
            archived=reg and method!='single'
            def rows(stage,seconds=10):
                trials=read(R/(g+'_'+method+'_'+stage+'.csv'))
                if stage!='qualification':
                    audit(trials,seconds)
                    logs.append(dict(panel=g,method=method,stage=stage,source='previous' if archived else 'rerun',trajectories=len(trials)))
                return trials
            fit=rows('fit');assert len(fit)==n
            status={};deployed={};restarted={}
            if not fault:
                status={int(t['design']):int(t['approved']) for t in rows('qualification')}
                ids=[7*i for i in status]
                for name in ('front','back'):
                    check=rows(name,6);assert [int(t['id']) for t in check]==ids
                restarted={int(t['id']):t for t in rows('restart')}
                deployed={int(t['id']):t for t in rows('deploy')}
                assert list(restarted)==ids and list(deployed)==[i+j for i in ids for j in range(7)]
            all_d=[]
            for i,t in enumerate(fit):
                assert int(t['id'])==7*i
                prefix=method+'_fit/'+str(i)+'.'
                def event(name):
                    b=z.get(prefix+name)
                    return int(b.split()[0])*.005 if b else None
                def seconds(x):return '' if x is None else round(x,4)
                trip=event('trip');sw=event('rescue');limit=event('limit');old=event('old')
                end=float(t['seconds']);stop=1-int(t['completed'])
                cand=i in status if archived else (prefix+'bin' in z)
                if not fault:assert cand==(i in status)
                passed=status.get(i,0)
                if method=='single':
                    assert trip==limit
                    if trip is not None:assert not cand and not passed and (sw is None or sw<trip)
                else:assert trip is None and sw is None
                if not archived and cand:
                    profile=z[prefix+'bin'];assert len(profile)==(16 if method=='four' else 4)
                    assert .05199<=struct.unpack('<f',profile[:4])[0]<=1.32001
                    if passed:assert profile==z[method+'/approved/'+str(i)+'.bin']
                if stop:assert not cand
                lead=round((end-trip)*1000) if trip is not None and stop else ''
                if lead!='':assert lead>0
                o=dict(panel=g,method=method,design=i,stop=stop,switch=int(sw!=None),switch_s=seconds(sw),trip=int(trip!=None),trip_s=seconds(trip),trip_to_stop_ms=lead,
                    limit_s=seconds(limit),old_limit_s=seconds(old),early_cross='' if archived else int(limit!=None),event=int(stop or trip!=None),
                    peak_deg=float(t['peak_deg']),max_m=float(t['max_x']),candidate=int(cand),qualified='' if fault else passed,
                    restart='' if fault else (int(restarted[7*i]['success']) if passed else 0),
                    deployed_passes='',deployment_stops='',all_seven='')
                if not fault:
                    trials=[deployed[7*i+j] for j in range(7)] if passed else []
                    o.update(deployed_passes=sum(int(t['success']) for t in trials),
                       deployment_stops=sum(1-int(t['completed']) for t in trials))
                    o.update(all_seven=int(o['deployed_passes']==7))
                all_d.append(o)
            outcomes_by_method[method]=all_d
            outcomes+=all_d
            def total(name):return sum(d[name] for d in all_d)
            leads=[d['trip_to_stop_ms'] for d in all_d if d['trip_to_stop_ms']!='']
            if leads:assert min(leads)>0
            bootfields=dict(panel=g,method=method,n=n,switches=total('switch'),trips=total('trip'),physical_stops=total('stop'),
                 trips_or_stops=total('event'),early_crossings='' if archived else total('early_cross'),
                 lead_n=len(leads),lead_min_ms=min(leads) if leads else '',lead_median_ms=np.median(leads) if leads else '',
                 peak_p95_deg=round(np.percentile([d['peak_deg'] for d in all_d],95),3),candidate=total('candidate'))
            for key in ('qualified','restart','deployed_passes','deployment_stops','all_seven'):
                bootfields[key]='' if fault else total(key)
            bootfields.update(scheduled='' if fault else 7*n,
                scheduled_pct='' if fault else round(100*total('deployed_passes')/(7*n),5),
                qualified_pct='' if fault else round(100*total('deployed_passes')/(7*total('qualified')),5))
            scores.append(bootfields)
            print(g,method,'physical',total('stop'),'sw',total('switch'),'trips',total('trip'),'fit',total('candidate'),'qualified',bootfields['qualified'],'pass',bootfields['deployed_passes'],'%',bootfields['scheduled_pct'])
            if not fault:
                for j,name in enumerate(['Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress']):
                    vals=[deployed[7*i+j] for i in range(n) if status.get(i)]
                    scenarios.append(dict(panel=g,method=method,condition=name,scheduled=n,tested=len(vals),success=sum(int(x['success']) for x in vals),stops=sum(1-int(x['completed']) for x in vals)))
        a=outcomes_by_method['single'];b=outcomes_by_method['legacy']
        for u,v in zip(a,b):
            if v['stop'] or u['event']:
                fails.append(dict(panel=g,design=u['design'],previous_stop=v['stop'],guarded_stop=u['stop'],switched=u['switch'],tripped=u['trip'],qualified=u['qualified'],passes=u['deployed_passes']))
        for other in ['legacy','four']:
            b=outcomes_by_method[other]
            for key in ['stop','candidate']+([] if fault else ['qualified','deployed_passes','all_seven']):
                scale=7 if key=='deployed_passes' else 1
                arr=np.array([xx[key]-yy[key] for xx,yy in zip(a,b)])
                change,lo,hi=interval(arr/scale)
                diffs.append(dict(panel=g,contrast='single minus '+other,metric=key,n=n,higher_on=int((arr>0).sum()),lower_on=int((arr<0).sum()),change_pp=change,low_pp=lo,high_pp=hi))
    write('summary',scores);write('by_design',outcomes);write('paired',diffs)
    write('conditions',scenarios);write('safety_events',fails);write('accounting',logs)
    print('Rerun trials',sum(x['trajectories'] for x in logs if x['source']=='rerun'))
if __name__=='__main__':main(sys.argv[1:] or groups)
