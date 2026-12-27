"""Audit the input panel, coverage, pose errors and outcomes. The scorer is the only reader of test truth."""
import io,gzip
import pandas as pd,numpy as np,sys,tarfile,struct
from pathlib import Path
R=Path('results')
def load(g,k,is_input=False):return pd.read_csv((Path('inputs') if is_input else R)/(g+'_'+k+'.csv'))
def check(a,seconds):
    stop=(a.peak_deg>35)|(a.max_x>3)|(a.get('roll_deg',0)>35)
    assert np.array_equal(stop,~a.completed.astype(bool))
    assert (a.seconds[~stop]==seconds).all()
    passed=~stop&(a.max_x<=.75)&(a.tail_x<=.1)&(a.tail_v<=.06)&(a.tail_deg<=2)
    assert np.array_equal(passed,a.success.astype(bool))
def ratio(a,b):return round(100*a/b,4) if b else None
def q90(x):return round(float(np.quantile(x,.90)),3) if len(x) else None
def mean(x):return round(float(np.mean(x)),3) if len(x) else None
def ci(fail,counts):
    r=np.random.default_rng(7316112);vals=[]
    for _ in range(20):
        i=r.integers(0,len(counts),(500,len(counts)))
        n=counts[i].sum(axis=1);valid=n>0
        vals.extend(100*fail[i].sum(axis=1)[valid]/n[valid])
    return np.percentile(vals,[2.5,97.5]).round(4)
seeds=set()
def audit(g):
    global seeds
    c=load(g,'cal',True)
    keys=set(map(tuple,c[['mass','height','radius','wheels','gyration']].to_numpy()))
    assert len(keys)==len(c) and not keys.intersection(seeds);seeds.update(keys)
    fit=load(g,'fit');check(fit,10);assert len(fit)==len(c)
    qual=load(g,'single_qualification')
    assert (qual.approved==qual.front*qual.back).all()
    for name in ['single_front','single_back']:
        a=load(g,name);check(a,6);assert (a.id==qual.design*32).all()
    caps=load(g,'capacity')
    ids=caps.design.to_numpy()
    assert np.array_equal(ids,qual.design[qual.approved==1].values)
    with tarfile.open(fileobj=io.BytesIO(gzip.decompress(Path(g+'_profiles.tar.gz').read_bytes())),mode='r:') as z:
        data={m.name:z.extractfile(m).read() for m in z if m.name.endswith(".bin")}
        for i in ids:
            prefix='profiles/'+g+'/'
            p=data[prefix+'single/approved/'+str(i)+'.bin']
            assert len(p)==4 and p==data[prefix+'single_fit/'+str(i)+'.bin']
            assert .052-1e-7<=struct.unpack('<f',p)[0]<=1.3200001
    d=load(g,'decisions')
    assert np.array_equal(d.design,np.repeat(ids,4))
    assert np.array_equal(d.slot,np.tile(range(4),len(ids)))
    a=load(g,'plus',True).iloc[(4*d.design+d.slot).to_numpy()].reset_index(drop=True)
    assert (d.design==a.design).all() and (d.slot==a.id%32).all()
    assert (np.floor(1000*(a.mass+a.wheels))==d.emptyG).all()
    assert (np.ceil(1000*a.payload)==d.loadG).all()
    assert (np.rint(a.radius*1000)==d.radiusMM).all()
    d['stratum']=a.robot;d['layout']=a.scenario
    d['mass_pct']=100*d.loadG/d.emptyG
    d['z']=a.ph;d['x']=a.pd;d['h']=a.height
    d['cap']=np.where(d.slot<2,np.repeat(caps.centered.values,4),np.repeat(caps.shifting.values,4))
    assert ((100*d.loadG<=d.emptyG*d.cap)==(d.prior==1)).all()
    assert ((d.allow<=d.estimated)&(d.estimated<=d.proof)&(d.proof<=d.prior)).all()
    assert ((d.allow==1)==(d.why=='none')).all()
    assert ((d.proof==0)|((d.nplus==2000)&(d.nminus==2000))).all()
    for k,tag in enumerate(['plus','minus','driveA','driveB']):
        sim=load(g,tag);check(sim,10)
        assert (sim.id==a.id+k*4).all()
        meta=load(g,tag,True).iloc[(4*d.design+d.slot).to_numpy()].reset_index(drop=True)
        assert (meta.id==sim.id).all()
        for col in ['design','mass','height','wheels','torque','payload','ph','pd','shift','radius','lash']:
            assert np.array_equal(meta[col],a[col])
        for field in ['success','completed','seconds']:d[tag+field]=sim[field]
    d['pass_n']=d.driveAsuccess+d.driveBsuccess
    d['stop_n']=2-d.driveAcompleted-d.driveBcompleted
    d['stop_proof']=2-d.pluscompleted-d.minuscompleted
    d['proof_passes']=d.plussuccess+d.minussuccess
    d['attempts']=(d.nplus>0).astype(int)+(d.nminus>0).astype(int)
    d['attempt_stops']=0;d['early']=0
    for tag in ['plus','minus']:
        n=d['n'+tag]
        stopped=(n>0)&(d[tag+'completed']==0)
        d['attempt_stops']+=stopped.astype(int)
        d['early']+=(stopped & ((n-1)*.005<d[tag+'seconds']) & (d.why=='limit')).astype(int)
    d['height_err']=np.where(d.estimated==1,1000*(d.up-d.z),np.nan)
    d['fore_err']=np.where(d.estimated==1,1000*(d.forward-d.x),np.nan)
    # A nominal moving endpoint is commanded in both engines. Gazebo models a servo.
    count=dict(panel=g,assigned=len(c),fit_stops=int((1-fit.completed).sum()),candidates=len(qual),qualified=len(ids),loads=len(d),
       attempts=d.attempts.sum(),attempt_stops=d.attempt_stops.sum(),early=d.early.sum(),
       complete_proofs=d.proof.sum(),estimates=d.estimated.sum(),checked_commands=d.checks.sum(),trials=len(c)+2*len(qual)+4*len(d))
    return d,count
def main(groups):
    rates=[];xyz=[];reasons=[];counts=[];pred=[];probes=[];pairs=[]
    for g in groups:
        d,count=audit(g);counts.append(count)
        if g=='dev':continue
        pred.append(d.assign(panel=g))
        print(count)
        for why,t in d.groupby('why'):
            reasons.append(dict(panel=g,reason=why,loads=len(t),would_pass=t.pass_n.sum(),would_stop=t.stop_n.sum()))
        for group in ['All','Low','High','Offset','Moving','standard','weak']:
            t=d if group=='All' else d[(d.layout==group)|(d.stratum==group)]
            e=t[t.estimated==1]
            xyz.append(dict(panel=g,layout=group,prior=t.prior.sum(),estimates=len(e),mae_up_mm=mean(e.height_err.abs()),
                bias_up_mm=mean(e.height_err),p90_up_mm=q90(e.height_err.abs()),mae_forward_mm=mean(e.fore_err.abs()),p90_forward_mm=q90(e.fore_err.abs()),
                noncentered=(e.x!=0).sum(),correct_sign=(e.x*e.forward>0).sum()))
            probes.append(dict(panel=g,layout=group,eligible=t.prior.sum(),launched=t.attempts.sum(),reaching_stop_if_continued=t.attempt_stops.sum(),early_limit=t.early.sum(),
                 interrupted=((t.why=='limit')|(t.why=='cancelled')).sum(),proof_pass=t.proof.sum(),unstable_passes=((t.proof==1)&(t.proof_passes<2)).sum()))
            for policy in ['all','prior','proof','allow']:
                a=t if policy=='all' else t[t[policy]==1]
                n=len(a)*2;ok=a.pass_n.sum();st=a.stop_n.sum()
                lo=hi=None
                if group=='All':
                    y=a.groupby('design').stop_n.agg(['count','sum']).reindex(t.design.unique(),fill_value=0)
                    lo,hi=ci(y['sum'].values,2*y['count'].values)
                rates.append(dict(panel=g,layout=group,policy=policy,offered=len(t)*2,admitted=n,passed=ok,failed=n-ok,stops=st,admit_pct=ratio(n,len(t)*2),
                        pass_pct=ratio(ok,n),stop_pct=ratio(st,n),stop_low=lo,stop_high=hi,kept_pct=ratio(ok,t.pass_n.sum()),withheld_passes=t.pass_n.sum()-ok,
                        designs=len(a.design.unique()),any_stop=a.design[a.stop_n>0].nunique(),any_failure=a.design[a.pass_n<2].nunique()))
                if group=='All':print(policy,n,ok,st,ratio(ok,n))
        low=d[d.slot==0].set_index('design');high=d[d.slot==1].set_index('design')
        assert np.array_equal(low.loadG,high.loadG)
        both=(low.estimated==1)&(high.estimated==1)
        pairs.append(dict(panel=g,paired=int(both.sum()),high_ranked_above_low=int((both&(high.up>low.up)).sum()),low_only=int(((low.allow==1)&(high.allow==0)).sum()),high_only=int(((low.allow==0)&(high.allow==1)).sum())))
        print(xyz[-7],pairs[-1])
    for name,r in [('outcomes',rates),('errors',xyz),('reasons',reasons),('counts',counts),('proofs',probes),('pairs',pairs)]:
        pd.DataFrame.from_records(r).to_csv(R/(name+'.csv'),index=False)
    pd.concat(pred).to_csv(R/'cases.csv',index=False)
if __name__=='__main__':main(sys.argv[1:] or ['dev','test','gztest'])
