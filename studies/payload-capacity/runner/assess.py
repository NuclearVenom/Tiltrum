"""Auditable held-out analysis. All denied runs remain in the counterfactual log."""
import sys,csv,tarfile,struct,io,gzip,math,subprocess
from pathlib import Path
import numpy as np
R=Path('results')
def read(p):
    with open(p) as f:return list(csv.DictReader(f))
def store(name,rows):
    if not rows:return
    with (R/(name+'.csv')).open('w') as f:
        w=csv.DictWriter(f,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def audit(filename,seconds):
    rows=read(filename)
    for r in rows:
        end=int(r['completed'])
        stop=float(r['peak_deg'])>35 or float(r.get('roll_deg',0))>35 or float(r['max_x'])>3
        assert stop==(not end),r
        assert not end or float(r['seconds'])==seconds
        assert float(r.get('max_drive',0))<=1.
        ok=end and float(r['max_x'])<=.75 and float(r['tail_deg'])<=2 and float(r['tail_x'])<=.1 and float(r['tail_v'])<=.06
        assert bool(ok)==bool(int(r['success'])),r
    return rows
def files(g):
    with tarfile.open(fileobj=io.BytesIO(gzip.decompress(Path(g+'_profiles.tar.gz').read_bytes())),mode='r:') as tf:
        return {m.name.split('/',2)[2]:tf.extractfile(m).read() for m in tf if m.isfile()}
def pct(a,b):return round(100*a/b,4) if b else ''
def mean(a):return round(float(np.mean(a)),3) if len(a) else ''
def resample(a,b):
    # Aggregate conditional event ratio, resample complete chassis with replacement.
    rng=np.random.default_rng(339201)
    a=np.asarray(a);b=np.asarray(b);pop=len(a);stats=[]
    if sum(b)==0:return ['','']
    for i in range(20):
        indices=rng.integers(pop,size=(500,pop));den=b[indices].sum(axis=1)
        nz=den>0
        stats.extend((100*a[indices].sum(axis=1)[nz]/den[nz]).tolist())
    return [round(float(x),4) for x in np.percentile(stats,[2.5,97.5])]
def score(groups):
    Path('build').mkdir(exist_ok=True)
    subprocess.run(['g++','-std=c++17','-O2','tests/admit.cpp','-o','build/admit'],check=True)
    summary=[];capacities=[];errors=[];out=[];admissions=[];counts=[];percond=[];seen=set();flags=[]
    for g in ['learn']+groups:
        cal=read('inputs/'+g+'_cal.csv')
        for a in cal:
            key=tuple(a[f] for f in ['mass','wheels','height','torque','lag','radius'])
            assert key not in seen
            seen.add(key)
        n=len(cal)
        def path(stage):return R/(g+'_'+stage+'.csv')
        z=files(g)
        fit=audit(path('fit'),10)
        assert len(fit)==n
        qualified=read(path('single_qualification'))
        elig=[int(r['design']) for r in qualified if int(r['approved'])]
        proposals=[int(r['design']) for r in qualified]
        rel=[audit(path('single_'+d),6) for d in ['front','back']]
        for a in rel:assert [int(r['id']) for r in a]==[32*i for i in proposals]
        for r in qualified:
            i=int(r['design'])
            assert int(r['approved'])==int(r['front'])*int(r['back'])
            if i in elig:
                p=z[f'single/approved/{i}.bin']
                assert len(p)==4 and p==z[f'single_fit/{i}.bin']
                assert round(struct.unpack('<f',p)[0]*1000)==int(r['f0'])
        stair=audit(path('stairs'),10)
        assert [int(r['id']) for r in stair]==[32*i+j for i in elig for j in range(16)]
        if g=='learn':
            counts.append(dict(panel=g,assigned=n,fitted=len(proposals),qualified=len(elig),fit_stops=sum(1-int(r['completed']) for r in fit),release_stops=sum(1-int(r['completed']) for a in rel for r in a),restart_pass='',stairs=len(stair),mission=0,total=n+sum(map(len,rel))+len(stair)))
            continue
        restart=audit(path('restart'),10); deploy=audit(path('deploy'),10)
        assert [int(r['id']) for r in restart]==[32*i for i in elig]
        assert [int(r['id']) for r in deploy]==[32*i+j for i in elig for j in range(16,23)]
        counts.append(dict(panel=g,assigned=n,fitted=len(proposals),qualified=len(elig),fit_stops=sum(1-int(r['completed']) for r in fit),release_stops=sum(1-int(r['completed']) for a in rel for r in a),restart_pass=sum(int(r['success']) for r in restart),stairs=len(stair),mission=len(deploy),total=n+sum(map(len,rel))+len(restart)+len(stair)+len(deploy)))
        caps={int(t['design']):(int(t['centered']),int(t['shifting'])) for t in read(path('capacity'))}
        assert list(caps)==elig
        meta={int(r['id']):r for part in ('stairs','deploy') for r in read('inputs/'+g+'_'+part+'.csv')}
        local=[];requests=[]
        for row in stair+deploy:
            idx=int(row['id']);i,j=divmod(idx,32);m=meta[idx];name=m['scenario']
            assert int(m['design'])==i and i in caps
            centered=(j%4<2) if j<16 else (j==17 or j==18)
            context='ladder' if j<16 else ('transfer' if j in (17,18,19,20) else 'severe' if j==22 else 'unloaded')
            k=0 if centered else 1
            weight=float(m['mass'])+float(m['wheels']);p=float(m['payload'])/weight
            if j<16:
                level=2000*(1+j//4)
                assert abs(p-level/10000)<1e-10
            else:level=math.ceil(10000*p)
            limit=caps[i][k]
            trial=dict(panel=g,stratum=cal[i]['robot'],design=i,trial=idx,context=context,layout=name,kind='centered' if centered else 'shifting',
              request_bp=level,capacity_pct=limit,within=int(level>0 and level<=100*limit),
              admitted=int(level>0 and level<=100*limit and context in ('ladder','transfer')),
              passed=int(row['success']),stop=1-int(row['completed']))
            local.append(trial)
            requests.append('%s %s %s %s %s\n'%(*caps[i],k+1,level,int(context in ('ladder','transfer'))))
        actual=subprocess.run(['build/admit'],input=''.join(requests),text=True,capture_output=True,check=True).stdout.splitlines()
        assert list(map(int,actual))==[r['admitted'] for r in local]
        out.extend(local)
        for context in ('ladder','transfer','severe','unloaded'):
            group=[r for r in local if r['context']==context]
            for name in dict.fromkeys(r['layout'] for r in group):
                use=[r for r in group if r['layout']==name]
                percond.append(dict(panel=g,context=context,layout=name,n=len(use),baseline_pass=sum(r['passed'] for r in use),baseline_stop=sum(r['stop'] for r in use),
                  within=sum(r['within'] for r in use),within_stop=sum(r['within']*r['stop'] for r in use),
                  admitted=sum(r['admitted'] for r in use),success=sum(r['admitted']*r['passed'] for r in use),stops=sum(r['admitted']*r['stop'] for r in use)))
        square={r['trial']:r for r in local}
        for i in elig:
            for k,title in enumerate(('centered','shifting')):
                limit=caps[i][k]
                seq=[[square[32*i+4*t+k*2+j] for j in range(2)] for t in range(4)]
                passpair=[all(r['passed'] for r in both) for both in seq]
                obs=20*next((t for t,ok in enumerate(passpair) if not ok),4)
                deaths=sum(r['stop'] for pair in seq for r in pair if r['admitted'])
                capacities.append(dict(panel=g,stratum=cal[i]['robot'],design=i,kind=title,estimate=limit,observed_prefix=obs,over=int(limit>obs),under=int(limit<obs),
                    any_stop=int(bool(deaths)),stops=deaths,pattern=''.join(str(int(v)) for v in passpair),nonmonotone=int(sum(passpair)*20>obs)))
        for subset in ['all','standard','weak']:
            ids=[i for i in elig if subset=='all' or cal[i]['robot']==subset]
            for title in ('centered','shifting'):
                rows=[t for t in capacities if t['panel']==g and t['kind']==title and (subset=='all' or t['stratum']==subset)]
                assert len(rows)==len(ids)
                take=sum(t['estimate']>0 for t in rows)
                row=dict(panel=g,stratum=subset,kind=title,qualified=len(rows),nonzero=take,mean_pct=mean([t['estimate'] for t in rows]),mean_observed_pct=mean([t['observed_prefix'] for t in rows]),
                    over=sum(t['over'] for t in rows),under=sum(t['under'] for t in rows),exact=sum(t['estimate']==t['observed_prefix'] for t in rows),
                    with_stop=sum(t['any_stop'] for t in rows),nonmonotone=sum(t['nonmonotone'] for t in rows))
                row.update(over_pct=pct(row['over'],take),design_stop_pct=pct(row['with_stop'],take))
                for s in range(0,81,20):row['cap_'+str(s)]=sum(t['estimate']==s for t in rows)
                summary.append(row)
            for context in ('ladder','transfer'):
                for title in ['both','centered','shifting']:
                    trials=[r for r in local if r['context']==context and (subset=='all' or r['stratum']==subset) and (title=='both' or r['kind']==title)]
                    for policy in ('all','fixed40','estimate'):
                        admission=[t for t in trials if policy=='all' or (policy=='fixed40' and t['request_bp']<=4000) or (policy=='estimate' and t['admitted'])]
                        accepted=len(admission);safe=sum(t['passed'] for t in admission);fall=sum(t['stop'] for t in admission)
                        potential=sum(t['passed'] for t in trials);dangers=sum(t['stop'] for t in trials)
                        lo=hi=''
                        if subset=='all' and title=='both' and policy=='estimate':
                            agg={i:[0,0] for i in ids}
                            for r in admission:
                                agg[r['design']][0]+=r['stop'];agg[r['design']][1]+=1
                            lo,hi=resample(*zip(*agg.values()))
                        admissions.append(dict(panel=g,stratum=subset,context=context,kind=title,policy=policy,qualified=len(ids),n=len(trials),accepted=accepted,passes=safe,
                            unsafe=accepted-safe,stops=fall,declined=len(trials)-accepted,withheld_pass=potential-safe,withheld_stops=dangers-fall,
                            admitted_pct=pct(accepted,len(trials)),pass_pct=pct(safe,accepted),stop_pct=pct(fall,accepted),stop_low=lo,stop_high=hi,retained_pct=pct(safe,potential)))
    for file,rows in [('accuracy',summary),('designs',capacities),('decisions',out),('admission',admissions),('conditions',percond),('accounting',counts)]:store(file,rows)
    print(*counts,sep='\n')
    for r in admissions:
        if r['stratum']=='all' and r['kind']=='both':
            print(*[r[k] for k in ['panel','context','policy','accepted','passes','stops','pass_pct','stop_pct','retained_pct']])
if __name__=='__main__':score(sys.argv[1:] or ['test','gztest'])
