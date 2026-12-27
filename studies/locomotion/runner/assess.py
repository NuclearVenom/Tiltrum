"""Independent endpoint audit and design-clustered uncertainty for locomotion."""
from pathlib import Path
import pandas as pd, numpy as np, subprocess
from panels import loads,routes,spec
R=Path('results')
def read(g,k,inp=False):return pd.read_csv((Path('inputs') if inp else R)/f'{g}_{k}.csv')
def put(n,a):pd.DataFrame(a).to_csv(R/(n+'.csv'),float_format='%.6f',index=False)
def load(g):
    a=read(g,'cal',True); q=read(g,'single_qualification'); n=len(a)
    assert n==spec[g][1] and len(a.design.unique())==n
    ok=q[q.approved==1].design
    assert (q.approved==(q.front&q.back)).all()
    b=read(g,'motion',True)
    assert np.array_equal(b.id,np.arange(n*60)) and (b.id//60==b.design).all()
    d=read(g,'motion')
    assert np.array_equal(d.id,b.id[b.design.isin(ok)])
    t=d.merge(b,on='id',validate='one_to_one').merge(read(g,'capacity'),on='design',validate='many_to_one')
    assert len(t)==60*len(ok)
    j=t.id%12;k=t.id//12%5
    t['load']=np.array(loads)[k]
    assert (t.scenario==np.array(routes)[j]).all()
    assert (t.max_drive<=1).all() and (t.seconds>0).all() and (t.seconds<=np.select([j==6,j==7],[12,16],10)).all()
    complete=(t.fault==0)&(t.physical_stop==0)
    assert (t.completed==complete).all() and (t.seconds[complete]==np.select([j==6,j==7],[12,16],10)[complete]).all()
    cross=(j>=10)&(t.furthest_x>.84)&(t.lift>=np.where(j==10,.025,.04)*t.radius)
    assert (t.crossed==cross).all()
    empty=np.floor(1000*(t.mass+t.wheels))
    allow=np.floor(empty*np.where(k>=3,t.shifting,t.centered)/100)
    t['tier']=np.select([k==0,(empty>=452)&(empty<=18480)&(np.ceil(t.payload*1000)<=allow)],['empty','within'],'outside')
    criteria={
      'travel':t.progress>=np.array([1,1,1,0,0,1.04,1.44,2.16,1,1,1,1])[j]*.70,
      'turn':t.turn_peak>=np.select([j==3,j==4,j==7],[78,168,330],0),
      'brake_speed':(j!=2)|(t.at_brake>=.26),'brake_distance':(j!=2)|(t.brake_m<=.34),'brake_time':(j!=2)|(t.brake_time<=1.8),
      'obstacle':(j<10)|cross}
    criteria['travel']|=j.isin([3,4])
    for c,limit in zip(['end_xy','end_heading','path_rmse','heading_rmse','speed_rmse','rate_rmse','tail_deg','tail_speed','tail_rate'],[.20,12,.18,16,.15,.55,2.5,.075,.22]):criteria[c]=t[c]<=limit
    fail=~pd.DataFrame(criteria)
    assert (t.success==(complete&~fail.any(axis=1))).all(),t.loc[t.success!=(complete&~fail.any(axis=1)),'id']
    return t,fail,len(q)
def stats(t):
    return dict(starts=len(t),completed=t.completed.sum(),passes=t.success.sum(),pass_pct=t.success.mean()*100,
      stops=len(t)-t.completed.sum(),physical=t.physical_stop.sum(),software=t.fault.sum(),misses=t.completed.sum()-t.success.sum(),crossings=t.crossed.sum(),
      limited_starts=(t.guard_pct>0).sum(),adapted_end=(t.yaw_scale!=1).sum())
def main():
    for name in ['frozen','panels']:subprocess.run(['sha256sum','-c','--quiet',str(R/(name+'.sha256'))],check=True)
    chassis=pd.concat([read(g,'cal',True) for g in spec])
    assert not chassis.duplicated(['mass','height','gyration','radius','wheels']).any()
    summary=[];groups=[];why=[];brakes=[];errors=[];designs=[]
    for g in spec:
        t,fail,fit=load(g);n=spec[g][1]
        rng=np.random.default_rng(spec[g][0]+11)
        by=t.groupby('design').success.sum()
        def ci(x):
            m=rng.choice(np.asarray(x),size=(10000,len(x)),replace=True).mean(axis=1)*100/60
            return np.percentile(m,[2.5,97.5])
        both=by.reindex(range(n),fill_value=0)
        lo,hi=ci(by);l2,h2=ci(both)
        summary.append(dict(group=g,designs=n,fit=fit,qualified=len(by),**stats(t),complete_pct=100*t.completed.mean(),
          low=lo,high=hi,assigned=n*60,all_pct=t.success.sum()*100/(n*60),all_low=l2,all_high=h2,perfect=(by==60).sum()))
        for i,cnt in both.items(): designs.append(dict(group=g,design=i,qualified=int(i in by.index),passes=cnt))
        for col,order in [('scenario',routes),('load',loads),('robot',['standard','weak']),('tier',['empty','within','outside'])]:
            for label in order:
                v=t[t[col]==label]
                if len(v):groups.append(dict(group=g,axis=col,name=label,**stats(v)))
        for name,v in [('All',t)]+list(t.groupby('scenario'))+list(t.groupby('load')):
            w=v[v.completed==1]
            why.append(dict(group=g,name=name,completed=len(w),misses=len(w)-w.success.sum(),**fail.loc[w.index].sum().to_dict()))
            errors.append(dict(group=g,name=name,completed=len(w),**{f'{c}_p{p}':w[c].quantile(p/100) for c in ['peak_deg','end_xy','end_heading','speed_rmse','rate_rmse','guard_pct'] for p in [50,95]}))
        b=t[(t.scenario=='Brake')&(t.completed==1)]
        ok=b.loc[b.brake_time<99,'brake_time']
        brakes.append(dict(group=g,completed=len(b),approach_ok=(b.at_brake>=.26).sum(),dwell=len(ok),overrun_median_m=b.brake_m.median(),overrun_p95_m=b.brake_m.quantile(.95),dwell_start_median_s=ok.median(),dwell_start_p95_s=ok.quantile(.95)))
        print(g,len(t),'starts',int(t.success.sum()),'passes. All endpoints reproduced.')
    for name,rows in [('summary',summary),('breakdowns',groups),('criteria',why),('braking',brakes),('errors',errors),('designs',designs)]:put(name,rows)
if __name__=='__main__':main()
