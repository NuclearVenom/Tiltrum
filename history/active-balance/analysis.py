"""Audit accepted profiles, paired restarts and all scheduled trial outcomes."""
from pathlib import Path
import struct,json,csv
import numpy as np
from collections import Counter
out=Path('results')
def read(path):
    with open(path) as f:return list(csv.DictReader(f))
def write(name,rows):
    with (out/name).open('w') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
def verify(rows):
    for r in rows:
        complete=float(r['peak_deg'])<=35 and float(r.get('roll_deg',0))<=35 and float(r['max_x'])<=3
        ok=complete and float(r['max_x'])<=.75 and float(r['tail_deg'])<=2 and float(r['tail_x'])<=.10 and float(r['tail_v'])<=.06
        assert int(r['completed'])==complete and int(r['success'])==ok,r
def key(r):return int(r['id'])//7
def ids(path):return {int(p.stem) for p in path.glob('*.bin')}
def matrix(rows,scope,n,k=7,metric='success'):
    a=np.zeros((n,k),dtype=np.int8)
    assert sorted(int(r['id']) for r in rows)==[7*i+j for i in sorted(scope) for j in range(k)]
    for r in rows:a[key(r),int(r['id'])%7]=int(r[metric])
    return a
def comparison(group,name,a,b):
    # Whole-design block bootstrap keeps the seven related tests together.
    delta=a.astype(float)-b
    per=100*delta.mean(axis=1)
    rng=np.random.default_rng(48376)
    low,high=np.percentile(rng.choice(per,(4000,len(per))).mean(axis=1),[2.5,97.5])
    return dict(group=group,comparison=name,designs=len(per),wins=int((delta>0).sum()),losses=int((delta<0).sum()),
      point_change=round(float(per.mean()),4),low95=round(float(low),4),high95=round(float(high),4))
def check_release(path,sign):
    if not path.exists():return False
    n,s,f,a,w,v,x=map(float,path.read_text().split())
    return n==1200 and s==sign and not f and a<.035**2*200 and w<.12**2*200 and v<.08**2*200 and x<.1**2*200
summary=[]; details=[]; calibrations=[]; audits=[]; pairs=[]; groups={}
for g,n in [('new',1024),('fast',1024),('gazebo',48)]:
    root=Path('profiles')/g
    all_ids=set(range(n))
    counts={}
    def fetch(tag):
        r=read(out/f'{g}_{tag}.csv');verify(r);counts[tag]=len(r);return r
    fit={}
    for label in ['passive','settle','active']:
        rows=fetch(label)
        matrix(rows,all_ids,n,1)
        valid=ids(root/label)
        reasons=Counter();npulse=nyaw=0
        for r in rows:
            i=key(r)
            src=root/label/str(i)
            f=src.with_suffix('.diag')
            status='stop'
            if f.exists():
                diag=f.read_text().strip().split(',')
                status=['fitted','incomplete','unsafe','unsettled','no_excitation','drift'][int(diag[0])]
                assert int(diag[1])==2000
                npulse+=int(diag[12])>0;nyaw+=int(diag[13])>0
                if status=='fitted':
                    assert struct.pack('<4f',*map(float,diag[4:8]))==src.with_suffix('.bin').read_bytes()
            assert (status=='fitted')==(i in valid)
            reasons[status]+=1
            audits.append(dict(group=g,method=label,design=i,status=status,passed=int(r['success']),pitch_updates=diag[2] if f.exists() else '',yaw_updates=diag[3] if f.exists() else '',drive_ticks=diag[12] if f.exists() else '',turn_ticks=diag[13] if f.exists() else ''))
        fit[label]=dict(candidates=len(valid),reasons=dict(reasons),drive=npulse,turn=nyaw,passed=sum(int(r['success']) for r in rows))
        calibrations.append(dict(group=g,method=label,designs=n,**{k:reasons[k] for k in 'fitted stop incomplete unsafe unsettled no_excitation drift'.split()},drive=npulse,turn=nyaw))
    active=ids(root/'active'); passive=ids(root/'passive');settle=ids(root/'settle')
    if g=='new':
        prior,cold=fetch('prior'),fetch('cold')
    else:
        previous=read('reference/calibrations.csv')
        assert passive=={int(r['design']) for r in previous if r['group']==g and r['status']=='accepted'}
        prev=read(f'reference/{g}_cal.csv')
        assert [r['success'] for r in prev]==[r['success'] for r in fetch('passive')]
        if g=='fast':
            ref=read('reference/fast_deploy.csv')
            prior,cold=([r for r in ref if int(r['active'])==mode] for mode in [3,0])
        else:prior,cold=(read('reference/gazebo_'+tag+'.csv') for tag in ['adaptive','cold'])
    verify(prior);verify(cold)
    base=matrix(prior,passive,n);defaults=matrix(cold,all_ids,n)
    modes={};result={};allowed={}
    for mode in (['lite','float'] if g=='gazebo' else ['lite','float','hybrid','fixed']):
        q=read(out/f'{g}_{mode}_qualification.csv')
        assert sorted(int(r['design']) for r in q)==sorted(active)
        approved=ids(root/mode/'approved')
        for side,sign in [('front',1),('back',-1)]:
            matrix(fetch(mode+'_'+side),active,n,1)
            for r in q:
                path=root/mode/side/(r['design']+'.release')
                assert check_release(path,sign)==bool(int(r[side])),path
        for r in q:
            i=int(r['design'])
            assert (i in approved)==(int(r['approved'])==1)==(r['front']==r['back']=='1')
            if i in approved:
                assert (root/mode/'approved'/f'{i}.bin').read_bytes()==(root/'active'/f'{i}.bin').read_bytes()
        full=fetch(mode+'_deploy')
        deployment=matrix(full,active,n)
        completed=matrix(full,active,n,7,'completed')
        restart=matrix(fetch(mode+'_restart'),active,n,1)
        mask=np.array([i in approved for i in range(n)])[:,None]
        scored=mask*deployment
        allowed[mode]=mask[:,0]
        result[mode]=scored
        blocked=active-approved
        a=len(approved);p=int(scored.sum());cond=p/(7*a)
        m=dict(group=g,mode=mode,designs=n,candidates=len(active),front=sum(int(r['front']) for r in q),
             back=sum(int(r['back']) for r in q),approved=a,restarts=int((mask*restart).sum()),
             passes=p,trials=a*7,conditional_pct=round(100*cond,3),all_scheduled=7*n,overall_pct=round(100*p/(7*n),3),
             all_seven=int((scored.sum(axis=1)==7).sum()),stops=int((mask*(1-completed)).sum()),
             screened_passes=int(deployment.sum())-p,screened_fails=len(blocked)*7-int(deployment.sum())+p,
             screened_stops=int((1-completed[sorted(blocked)]).sum()),screened_restart_passes=int(restart[sorted(blocked)].sum()),
             yaw_within_10=sum(key(r) in approved and float(r['yaw_deg'])<=10 for r in full))
        summary.append(m)
        scenarios=[]
        for j,kind in enumerate(['Empty','Low load','High load','Off-center','Sliding','Push','Combined']):
            d=dict(group=g,mode=mode,scenario=kind,approved=a,passes=int(scored[:,j].sum()),stops=int((mask[:,0]*(1-completed[:,j])).sum()),designs=n,prior=int(base[:,j].sum()),cold=int(defaults[:,j].sum()))
            details.append(d);scenarios.append(d)
        modes[mode]=dict(m,scenarios=scenarios)
        pairs.append(comparison(g,mode+' vs previous (all)',scored,base))
        pairs.append(comparison(g,mode+' vs cold (all)',scored,defaults))
        pairs.append(comparison(g,mode+' vs cold (approved)',scored[mask[:,0]],defaults[mask[:,0]]))
        if mode=='lite' and g!='gazebo':
            for tag,limit in [('late',n)]+([('fine',64)] if g=='new' else []):
                test=matrix(fetch('lite_'+tag),active & set(range(limit)),n)
                sel=mask[:,0] & (np.arange(n)<limit)
                pairs.append(comparison(g,tag+' vs lite',test[sel],scored[sel]))
                modes[mode][tag]=[int(test[sel].sum()),int(scored[sel].sum()),int(sel.sum()*7)]
    common=allowed['lite'] & allowed['float']
    pairs.append(comparison(g,'lite vs float (common)',result['lite'][common],result['float'][common]))
    pairs.append(comparison(g,'lite vs float (all)',result['lite'],result['float']))
    groups[g]=dict(n=n,fit=fit,modes=modes,prior=int(base.sum()),cold=int(defaults.sum()),rollouts=sum(counts.values()),counts=counts,
        added=len(active-settle),lost=len(settle-active),steady=len(settle-passive),unsteady=len(passive-settle))
    print(g,n,fit,'previous',base.sum(),'cold',defaults.sum(),'added/lost by excitation',len(active-settle),len(settle-active),'runs',sum(counts.values()))
write('summary.csv',summary);write('scenarios.csv',details);write('fits.csv',calibrations);write('calibrations.csv',audits);write('comparisons.csv',pairs)
(out/'audit.json').write_text(json.dumps(dict(groups=groups,pairs=pairs),indent=2)+'\n')
print('Checked',sum(g['rollouts'] for g in groups.values()),'simulated runs and',sum(r['approved'] for r in summary),'approved profiles')
