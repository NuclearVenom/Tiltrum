"""Read archived candidate files and outcomes without invoking either simulator."""
import csv,sys,json,struct,tarfile,math
import numpy as np
from pathlib import Path
from distribution import SCENARIOS
from scipy.stats import binomtest
root=Path('results')
panels={'reduced':1024,'gazebo':48}
methods=['single','four','pid','lqr','rls']
def read(path):
    with path.open() as f:return list(csv.DictReader(f))
def save(name,rows):
    with (root/name).open('w') as f:
        w=csv.DictWriter(f,rows[0].keys(),lineterminator='\n');w.writeheader();w.writerows(rows)
def percent(a):return round(100.*float(a),5)
def paired(a,b):
    v=(a.astype(float)-b).mean(axis=1)
    rng=np.random.default_rng(895106)
    # Bootstrap at the robot level, keeping all repeats and both methods together.
    boot=np.concatenate([rng.choice(v,(500,len(v))).mean(1) for _ in range(20)])
    lo,hi=np.percentile(boot,[2.5,97.5])
    return dict(nrobots=len(v),starts=int(a.size),only_single=int((a>b).sum()),only_other=int((b>a).sum()),
                delta_pp=percent(v.mean()),low_pp=percent(lo),high_pp=percent(hi))
def check(row):
    assert int(row['success'])==int(int(row['completed']) and float(row['max_x'])<=.75 and
        float(row['tail_deg'])<=2 and float(row['tail_x'])<=.10 and float(row['tail_v'])<=.06),row
    if 'common_error' in row:
        assert float(row['common_error'])<1e-6 and abs(float(row['max_drive']))<=1
        if int(row['completed']):assert int(row['frames'])==round(float(row['seconds'])*200)
def suffix(g,k):return root/f'{g}_{k}.csv'
def group(g,n):
    def get(k):return read(suffix(g,k))
    design=set(range(n))
    candidate={};ready={};by={};meta={};excluded={};profiles=[];runs=0
    all_inputs={k:read(Path('inputs')/f'{g}_{k}.csv') for k in ['cal','front','back','restart','deploy']}
    for stage,rr in all_inputs.items():
        assert len(rr)==n*(7 if stage=='deploy' else 1)
        for j,row in enumerate(rr):
            idx=j//7 if stage=='deploy' else j
            assert int(row['design'])==idx and int(row['id'])==(j if stage=='deploy' else j*7)
            for field in ['mass','height','gyration','radius','lash','asym']:
                assert row[field]==all_inputs['cal'][idx][field]
    for arm in methods:
        a=b=design
        if arm in ('single','four'):
            q=get(arm+'_qualification')
            assert all(int(row['approved'])==(int(row['front']) and int(row['back'])) for row in q)
            a=set(int(r['design']) for r in q)
            b=set(int(r['design']) for r in q if int(r['approved']))
            meta[arm]=dict(front=sum(int(r['front']) for r in q),back=sum(int(r['back']) for r in q))
            for stage,expected in [('fit',design),('front',a),('back',a)]:
                rows=get(arm+'_'+stage);runs+=len(rows)
                assert [int(r['id']) for r in rows]==[7*i for i in sorted(expected)]
                for r in rows:check(r)
        candidate[arm],ready[arm]=a,b
        by[arm]={}
        for tag,w in [('restart',1),('deploy',7)]:
            rows=get(arm+'_'+tag);runs+=len(rows)
            assert [int(r['id']) for r in rows]==[i*7+j for i in sorted(a) for j in range(w)]
            m=np.zeros((n,w),bool);joint=m.copy();stops=m.copy()
            for r in rows:
                check(r);i,j=divmod(int(r['id']),7);m[i,j]=int(r['success'])
                joint[i,j]=m[i,j] and float(r['yaw_deg'])<=10
                stops[i,j]=not int(r['completed'])
            for key,arr in [(tag,m),(tag+'_joint',joint),(tag+'_stops',stops)]:by[arm][key]=arr
    with tarfile.open(g+'_profiles.tar.gz') as t:
        stored={member.name:t.extractfile(member).read() for member in t if member.isfile()}
        for arm in ('single','four'):
            size=4 if arm=='single' else 16
            for i in range(n):
                prefix=f'profiles/{g}/{arm}_fit/{i}'
                approved=f'profiles/{g}/{arm}/approved/{i}.bin'
                def getbytes(k):
                    return stored.get(k)
                diag=getbytes(prefix+'.diag');p=getbytes(prefix+'.bin');pub=getbytes(approved)
                assert (i in candidate[arm])==(p is not None)
                assert (i in ready[arm])==(pub is not None)
                if pub is not None:assert pub==p
                status='stop';fields=['']*4;updates=['','']
                if diag:
                    parts=diag.decode().strip().split(',')
                    status=['fit','incomplete','unsafe','unsettled','excitation','drift'][int(parts[0])]
                    updates=parts[2:4]
                    if arm=='single':assert int(parts[3])==int(parts[13])==0 and float(parts[6])==62 and float(parts[7])==0
                assert (status=='fit')==(p is not None)
                if p is not None:
                    assert len(p)==size
                    v=struct.unpack('<'+'f'*(size//4),p);fields[:len(v)]=v
                    assert .052-1e-7<=v[0]<=1.320001 and int(updates[0])>=2
                profiles.append(dict(panel=g,method=arm,design=i,fit_status=status,approved=int(i in ready[arm]),pitch_updates=updates[0],yaw_updates=updates[1],length=fields[0],drive=fields[1],yaw=fields[2],mismatch=fields[3]))
    joint=ready['single']&ready['four']
    bothfit=candidate['single']&candidate['four']
    summary=[];comparisons=[];conditions=[];ledger=[]
    for arm in methods:
        mask=lambda s:np.array([i in s for i in range(n)])
        valid=mask(ready[arm])
        score=by[arm]['deploy'];actual=score[valid];common=score[sorted(joint)]
        common_r=by[arm]['restart'][sorted(joint)]
        summary.append(dict(panel=g,method=arm,assigned=n,fitted=len(candidate[arm]) if arm in meta else '',
            front_ok=meta.get(arm,{}).get('front',''),back_ok=meta.get(arm,{}).get('back',''),eligible=int(valid.sum()),
            restart=int(by[arm]['restart'][valid].sum()),passes=int(actual.sum()),tested=int(actual.size),
            scheduled=n*7,scheduled_pct=percent(actual.sum()/(n*7)),eligible_pct=percent(actual.mean()),
            all_seven=int(actual.all(1).sum()),stops=int(by[arm]['deploy_stops'][valid].sum()),
            joint_pass=int(by[arm]['deploy_joint'][valid].sum()),common_n=len(joint),common_pass=int(common.sum()),
            common_pct=percent(common.mean()),common_restart=int(common_r.sum()),
            common_joint=int(by[arm]['deploy_joint'][sorted(joint)].sum())))
        for i,label in enumerate(SCENARIOS):
            conditions.append(dict(panel=g,method=arm,scenario=label,passed=int(actual[:,i].sum()),eligible=int(valid.sum()),scheduled=n,common_pass=int(common[:,i].sum()),common_n=len(joint)))
        for i in range(n):
            ledger.append(dict(panel=g,method=arm,design=i,eligible=int(valid[i]),restart=int(by[arm]['restart'][i].sum()) if valid[i] else '',passed=int(score[i].sum()) if valid[i] else '',scheduled_credit=int(valid[i]*score[i].sum()),common=int(i in joint)))
        if arm=='single':continue
        for cohort,testset in [('all',design),('common',joint),('both_fit_diagnostic',bothfit)]:
            idx=sorted(testset)
            def find(name,metric):
                ary=by[name][metric]
                if cohort=='all':ary=ary&mask(ready[name])[:,None]
                return ary[idx]
            for endpoint in ['deploy','deploy_joint','restart']:
                diff=paired(find('single',endpoint),find(arm,endpoint))
                comparisons.append(dict(panel=g,cohort=cohort,other=arm,endpoint=endpoint,**diff))
    detail=dict(trajectories=runs,both_fitted=len(bothfit),both_qualified=len(joint),
            single_only_qualified=len(ready['single']-joint),four_only_qualified=len(ready['four']-joint),
            neither_qualified=n-len(ready['single']|ready['four']))
    print(g,detail)
    for r in summary:print(r['method'],r['eligible'],r['restart'],r['passes'],r['scheduled_pct'],r['common_pass'],r['common_pct'])
    for c in comparisons:
        if c['endpoint']=='deploy' and c['other']=='four':print(c)
    for name,rows in [('summary',summary),('differences',comparisons),('scenarios',conditions),('profiles',profiles),('designs',ledger)]:
        save(g+'_'+name+'.csv',rows)
    (root/f'{g}_audit.json').write_text(json.dumps(detail,indent=2)+'\n')
for g in sys.argv[1:] or list(panels):group(g,panels[g])
