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
        if r['roll_deg']>35:return 'roll'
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
            if mode==2:
                assert r['gL']>0 and r['gR']>0 and abs(r['bhat'])<=.200001
                assert abs((r['gL']-r['gR'])/(r['gL']+r['gR'])-r['bhat'])<2e-7
            if mode==3:assert r['bhat']==0
        r.update(design=id//7,scenario=src[id]['scenario'],joint=int(r['success'] and r['yaw_deg']<=10))
        assert int(src[id]['design'])==r['design']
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
def compare(panel,label,a,b,metric):
    assert [r['id'] for r in a]==[r['id'] for r in b]
    diff=collections.defaultdict(list)
    for r,s in zip(a,b):
        assert abs(r['asym']-s['asym'])<1.e-9
        diff[r['design']].append(s[metric]-r[metric])
    xs=[100*st.mean(v) for v in diff.values()]
    assert len(xs)==100 and len({len(v) for v in diff.values()})==1
    rng=random.Random(741061)
    vals=[sum(rng.choices(xs,k=100))/100 for j in range(5000)]
    return dict(panel=panel,comparison=label,criterion=metric,net_pp=st.mean(xs),
             gained=sum(x>0 for v in diff.values() for x in v),lost=sum(x<0 for v in diff.values() for x in v),
             ci_low_pp=pct(vals,.025),ci_high_pp=pct(vals,.975))
def identify(panel,group,t,key):
    rows=[r for r in t if math.isfinite(r[key])]
    err=[abs(r[key]-r['asym'])*100 for r in rows]
    return dict(panel=panel,group=group,when=key,available=len(rows),total=len(t),
             right_sign=sum(r[key]*r['asym']>0 for r in rows) if t[0]['asym'] else '',
             wrong_sign=sum(r[key]*r['asym']<0 for r in rows) if t[0]['asym'] else '',
             zero_estimate=sum(r[key]==0 for r in rows),median_abs_error_pp=st.median(err),
             p95_abs_error_pp=pct(err,.95),mean_abs_error_pp=st.mean(err))
def load():
    src=manifest('cases.csv'); new=manifest('fresh.csv')
    assert not ({r['mass'] for r in src.values()} & {r['mass'] for r in new.values()})
    assert len(new)==700 and len({r['asym'] for r in new.values()})==100
    unseen=read(R/'unseen.csv')
    m=read(R/'mismatch.csv'); f=read(R/'feedback.csv')
    panels={
      'mismatch':{'original':read('reference/asymmetric.csv'),'feedback':f,'adaptive':m},
      'nominal':{'original':read('reference/main.csv'),'adaptive':read(R/'nominal.csv')},
      'unseen':{'original':[r for r in unseen if r['active']==1],
                'adaptive':[r for r in unseen if r['active']==2]}}
    assert len(unseen)==1400
    for panel,datasets in panels.items():
        ids=[i for i in range(700) if panel!='mismatch' or i%7 in (0,5,6)]
        for mode,rows in datasets.items():
            validate(rows,ids,dict(original=1,feedback=3,adaptive=2)[mode],
                     new if panel=='unseen' else src,panel=='unseen')
            if panel!='unseen': assert all(r['asym']==(.05 if panel=='mismatch' else 0) for r in rows)
    return panels
def compare_heading(panel,label,a,b):
    """Resample entire designs, including all corresponding controller rows."""
    diff=collections.defaultdict(list)
    for r,s in zip(a,b):
        assert r['id']==s['id']
        diff[r['design']].append(r['yaw_deg']-s['yaw_deg'])
    vals=list(diff.values())
    assert len(vals)==100
    raw=[x for trialset in vals for x in trialset]
    rng=random.Random(741062)
    draws=[st.median(x for trialset in rng.choices(vals,k=len(vals)) for x in trialset) for j in range(5000)]
    return dict(panel=panel,reference=label,median_paired_reduction_deg=st.median(raw),
        ci_low_deg=pct(draws,.025),ci_high_deg=pct(draws,.975),
        smaller=sum(v>1e-6 for v in raw),larger=sum(v< -1e-6 for v in raw),equal_within_1e_6=sum(abs(v)<=1e-6 for v in raw))
def breakdown(panels):
    data=[]; src=manifest('fresh.csv');old=manifest('cases.csv')
    for panel,ds in panels.items():
        for mode,t in ds.items():
            for r in t:
                p=(src if panel=='unseen' else old)[int(r['id'])]
                r['ratio']=float(p['torque'])/(float(p['radius'])*9.81*(float(p['mass'])+float(p['payload'])))
            groups=[('drive_ratio',[0,.25,.35,.50,.75,2],lambda row:row['ratio'])]
            if panel=='unseen':
                groups.append(('abs_mismatch',[0,.05,.08,.12],lambda row:abs(row['asym'])))
            for metric,edges,fn in groups:
                for lo,hi in zip(edges,edges[1:]):
                    rows=[r for r in t if lo<fn(r)<=hi]
                    if not rows: continue
                    data.append(dict(panel=panel,mode=mode,variable=metric,lower_exclusive=lo,upper_inclusive=hi,n=len(rows),
                         passed=int(sum(r['success'] for r in rows)),joint=sum(r['joint'] for r in rows),
                         early_stops=int(sum(1-r['completed'] for r in rows)),
                         median_peak_yaw_deg=st.median(r['yaw_deg'] for r in rows)))
    write('sensitivity.csv',data)

def main():
    digest=hashlib.sha256(Path('src/TwoWheelYaw.h').read_bytes()).hexdigest()
    assert digest==Path('results/controller.sha256').read_text().split()[0]
    panels=load()
    heading=[]; breakdown(panels)
    overall=[]; detail=[]; changes=[]; estimates=[]; misses=[]
    for panel,ds in panels.items():
        for mode,t in ds.items():
            overall.append(stats(panel,mode,'All',t))
            for sc in dict.fromkeys(r['scenario'] for r in t):
                detail.append(stats(panel,mode,sc,[r for r in t if r['scenario']==sc]))
            if mode!='adaptive':
                heading.append(compare_heading(panel,mode,t,ds['adaptive']))
                for key in ('success','joint','completed'):
                    changes.append(compare(panel,'adaptive minus '+mode,t,ds['adaptive'],key))
        a=ds['adaptive']
        for k in ('hat2','hat5','bhat'):
            estimates.append(identify(panel,'All',a,k))
            if panel=='unseen':
                for side in [-1,1]:
                    estimates.append(identify(panel,'Left stronger' if side>0 else 'Right stronger',
                                     [r for r in a if r['asym']*side>0],k))
        for r,s in zip(ds['original'],a):
            if not s['joint']:
                misses.append(dict(panel=panel,id=int(s['id']),design=s['design'],scenario=s['scenario'],
                  reason=reason(s) if not s['success'] else 'yaw only',was_pass=int(r['success']),
                  seconds=s['seconds'],yaw_deg=s['yaw_deg'],asym=s['asym'],bhat=s['bhat'],limited=s['limited']))
    for name,data in [('heading',heading),('summary',overall),('by_scenario',detail),('paired',changes),('identification',estimates),('misses',misses)]:
        write(name+'.csv',data)
    print('All score, pairing, allocation and estimator consistency checks passed.')
    print((R/'summary.csv').read_text())
if __name__=='__main__':main()
