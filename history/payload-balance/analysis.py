"""Validate scores and summarize paired designs. Python 3 standard library."""
from pathlib import Path
import csv, hashlib, math, statistics as st, random, collections
R=Path('results')
def read(file):
    with open(file) as f:
        return [{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
def manifest(file):
    with open(file) as f: return {int(row['id']):row for row in csv.DictReader(f)}
def write(file,table):
    with open(R/file,'w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(table[0]),lineterminator='\n')
        w.writeheader();w.writerows(table)
def pct(vals,p):
    a=sorted(vals); i=(len(a)-1)*p; k=int(i)
    if k==len(a)-1:return a[k]
    return a[k]+(a[k+1]-a[k])*(i-k)
def reason(r):
    if not r['completed']:
        if r['peak_deg']>35:return 'pitch'
        if r.get('roll_deg',0)>35:return 'roll'
        assert r['max_x']>3
        return 'displacement'
    return '+'.join(k for k,c in [('max_x',.75),('tail_x',.1),('tail_v',.06),('tail_deg',2)] if r[k]>c) or 'pass'
def validate(rows,ids,mode,src,fresh=False):
    assert [r['id'] for r in rows]==ids
    for r in rows:
        id=int(r['id'])
        assert r['active']==mode and r['success']==(reason(r)=='pass')
        assert r['completed']==(r['peak_deg']<=35 and r['roll_deg']<=35 and r['max_x']<=3)
        assert 0<r['frames']<=2000 and abs(r['seconds']-r['frames']/200)<1e-7
        if r['completed']:assert r['frames']==2000
        if fresh:assert abs(r['asym']-float(src[id]['asym']))<1e-9
        if 'max_drive' in r:
            assert r['max_drive']<=1 and r['common_error']<1e-7
            assert 0<=r['limited']<=r['frames']
            if mode in (2,4,5,6,7):
                assert r['gL']>0 and r['gR']>0 and abs(r['bhat'])<=.200001
                assert abs((r['gL']-r['gR'])/(r['gL']+r['gR'])-r['bhat'])<2e-7

        r.update(design=id//7,scenario=src[id]['scenario'],joint=int(r['success'] and r['yaw_deg']<=10))
        assert int(src[id]['design'])==r['design']
        p=src[id]
        r['ratio']=float(p['torque'])/(9.81*float(p['radius'])*(float(p['mass'])+float(p['payload'])))
        r['moving']=int(p['shift']=='1' or float(p['shift'])>0)
def stats(panel,mode,sc,t):
    n=len(t); y=[r['yaw_deg'] for r in t]
    bydesign=collections.defaultdict(list)
    for r in t:bydesign[r['design']].append(r['success'])
    out=dict(panel=panel,mode=mode,scenario=sc,n=n,
             passes=int(sum(r['success'] for r in t)),stops=int(sum(1-r['completed'] for r in t)),
             joint_passes=sum(r['joint'] for r in t),yaw_over10=sum(x>10 for x in y),
             yaw_median_deg=st.median(y),yaw_p95_deg=pct(y,.95),side_median_m=st.median(r['side_m'] for r in t),
             all_pass_designs=sum(all(v) for v in bydesign.values()),designs=len(bydesign))
    for k in ('limited','frames'):
        out[k]=int(sum(r[k] for r in t)) if k in t[0] else ''
    out['peak_common_error']=max((r.get('common_error',0) for r in t)) if 'common_error' in t[0] else ''
    return out
def dataset(panel):
    if panel=='planar':
        src=manifest(R/'planar_inputs.csv')
        rows=read(R/'planar.csv')
        assert len(rows)==21504
        for r in rows:
            i=int(r['id'])
            assert r['success']==(reason(r)=='pass')
            assert r['completed']==(r['peak_deg']<=35 and r['max_x']<=3)
            p=src[i]
            r.update(design=i//7,scenario=p['scenario'],moving=int(float(p['shift'])),
                     ratio=float(p['torque'])/(9.81*float(p['radius'])*(float(p['mass'])+float(p['payload']))))
        d={2:[r for r in rows if r['active']==2],4:[r for r in rows if r['active']==4]}
        for t in d.values():assert [r['id'] for r in t]==list(range(10752))
        return d
    if panel=='primary':
        src=manifest('fresh.csv')
        d={2:read(R/'baseline.csv'),4:read(R/'updated.csv')}
    if panel=='prior':
        src=manifest('reference/fresh.csv')
        d={2:[r for r in read('reference/unseen.csv') if r['active']==2],4:read(R/'prior.csv')}
    if panel=='confirm':
        src=manifest('confirm.csv')
        d={2:read(R/'confirm_old.csv'),7:read(R/'confirm_new.csv')}
    if panel=='ablation':
        src=manifest('fresh.csv')
        d={k:[r for r in v if r['moving']] for k,v in dataset('primary').items()}
        extra=read(R/'ablation.csv')
        assert len(extra)==400
        d.update({k:[r for r in extra if r['active']==k] for k in [5,6]})
    ids=[i for i in range(700) if panel!='ablation' or i%7 in (4,6)]
    assert len(src)==700 and len({p['asym'] for p in src.values()})==100
    for k,t in d.items():validate(t,ids,k,src,True)
    return d
def paired(panel,subset,a,b,metric):
    assert [r['id'] for r in a]==[r['id'] for r in b]
    grouped=collections.defaultdict(list)
    for x,y in zip(a,b):
        grouped[x['design']].append(int(y[metric])-int(x[metric]))
    deltas=[(sum(v),len(v)) for v in grouped.values()]
    gain=sum(z>0 for v in grouped.values() for z in v)
    lost=sum(z<0 for v in grouped.values() for z in v)
    rng=random.Random(980776)
    vals=[]
    for j in range(4000):
        delta,total=zip(*rng.choices(deltas,k=len(deltas)))
        vals.append(100*sum(delta)/sum(total))
    return dict(panel=panel,subset=subset,criterion=metric,active=int(b[0]['active']),n=len(a),designs=len(grouped),
           old=int(sum(r[metric] for r in a)),new=int(sum(r[metric] for r in b)),gained=gain,lost=lost,
           net_pp=100*(gain-lost)/len(a),low_pp=pct(vals,.025),high_pp=pct(vals,.975))
def observer(panel,a,b):
    moving=[(x,y) for x,y in zip(a,b) if y['moving']]
    results=[]
    for phase,true,est in [('3.50 s','true35','est35'),('4.50 s','true45','est45'),('Last update','true45','final_offset')]:
        pairs=[(x,y) for x,y in moving if x['completed'] and y['completed']]
        for i,mode in enumerate([a[0]['active'],b[0]['active']]):
            t=[p[i] for p in pairs]
            residual=[abs(r[true]-r[est]) for r in t]
            sign=[(r[true]-r['true3'])*(r[est]-r['est3'])>0 for r in t]
            results.append(dict(panel=panel,phase=phase,active=int(mode),n_paired_finish=len(t),n_total=len(moving),
                 correct_direction=sum(sign),median_abs_error_deg=st.median(residual),p95_abs_error_deg=pct(residual,.95),
                 median_late_rms_deg=st.median(r['late_rmse'] for r in t),median_tail_rms_deg=st.median(r['tail_rmse'] for r in t)))
    return results
def failure_counts(panel,mode,rows):
    # An end time of exactly 3.00 s still precedes the first forced time step.
    for name,group in [('All',rows), ('Weak',[r for r in rows if r['ratio']<=.25]),
                        ('Moving',[r for r in rows if r['moving']])]:
        failures=[r for r in group if not r['success']]
        stops=[r for r in failures if not r['completed']]
        why=collections.Counter(reason(r) for r in stops)
        assert sum(why[k] for k in ('pitch','roll','displacement'))==len(stops)
        yield dict(panel=panel,active=mode,subset=name,n=len(group),failures=len(failures),
                   pitch_stops=why['pitch'],roll_stops=why['roll'],travel_stops=why['displacement'],
                   stopped_by_3s=sum(r['seconds']<=3 for r in stops),
                   stopped_after_3s=sum(r['seconds']>3 for r in stops),
                   completed_but_failed=len(failures)-len(stops))

def main(panels):
    breakdown=[];sums=[];changes=[];details=[];sizing=[];offsets=[];fails=[];subset=[]
    for panel in panels:
        d=dataset(panel)
        for mode,t in d.items():
            if panel!='planar':
                sums.append(stats(panel,mode,'All',t))
                breakdown.extend(failure_counts(panel,mode,t))
                for label in dict.fromkeys(r['scenario'] for r in t):
                    details.append(stats(panel,mode,label,[r for r in t if r['scenario']==label]))
            for lo,hi in [(0,.25),(.25,.35),(.35,.5),(.5,.75),(.75,2)]:
                rows=[r for r in t if lo<r['ratio']<=hi]
                sizing.append(dict(panel=panel,active=mode,lower_exclusive=lo,upper_inclusive=hi,n=len(rows),
                     passes=int(sum(r['success'] for r in rows)),stops=int(sum(1-r['completed'] for r in rows))))
            if mode==2:continue
            for key in ['success','completed']+(['joint'] if panel!='planar' else []):
                changes.append(paired(panel,'All',d[2],t,key))
            for label,match in [('Weak',lambda r:r['ratio']<=.25),('Moving',lambda r:r['moving'])]:
                if panel=='ablation':continue
                a,b=([r for r in rows if match(r)] for rows in (d[2],t))
                for key in ['success','completed']:
                    subset.append(paired(panel,label,a,b,key))
            if panel in ('primary','confirm'):offsets.extend(observer(panel,d[2],t))
            if panel not in ('ablation','planar'):
                for x,y in zip(d[2],t):
                    if y['success']==0 or x['success']==0:
                        fails.append(dict(panel=panel,id=int(x['id']),scenario=x['scenario'],ratio=x['ratio'],
                          previous=reason(x),updated=reason(y),seconds=y['seconds'],peak_deg=y['peak_deg'],
                          yaw_deg=y['yaw_deg'],slip_s=y['spin_s'],drive_limit_s=y['voltage_s']))
    for name,data in [('summary',sums),('failure_counts',breakdown),('by_scenario',details),('drive_ratio',sizing),('paired',changes),('subsets',subset),('observer',offsets),('failures',fails)]:
        if data:write(name+'.csv',data)
    print('All pairing, scoring and command checks passed for',panels)
    print((R/'paired.csv').read_text())
if __name__=='__main__':
    import sys
    main(sys.argv[1:] or ['primary','prior','confirm','ablation','planar'])
