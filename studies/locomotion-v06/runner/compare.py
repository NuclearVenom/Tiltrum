"""Audit raw endpoints and compare paired held-out starts. Run after both engines."""
from pathlib import Path
import numpy as np,pandas as pd,hashlib,subprocess,sys
from panels import spec,routes,loads
R=Path('results')
def read(g,k,inp=False):return pd.read_csv((Path('inputs') if inp else R)/f'{g}_{k}.csv')
def check(g):
    q=read(g,'single_qualification')
    b=read(g,'motion',True)
    n=spec[g][1]
    assert np.array_equal(b.id,np.arange(n*60)) and (b.id//60==b.design).all()
    assert not q.design.duplicated().any() and (q.approved==(q.front&q.back)).all()
    ok=q[q.approved==1].design
    b=b[b.design.isin(ok)].set_index('id',drop=False)
    assert len(b)==len(ok)*60
    return b,n,len(q),len(ok)
def readruns(g,tag,b):
    stress=tag.endswith('stress')
    t=read(g,tag).set_index('id',drop=False)
    ix=b.id%12
    expected=b[b.id%60>=48] if tag=="without" else b if tag.endswith('motion') else b[ix.isin([0,2,5])] if stress else b[ix==11]
    assert t.index.equals(expected.index),(g,tag,len(t),len(expected))
    t=t.join(expected[['design','robot','scenario','radius']])
    t['load']=np.array(loads)[t.id//12%5]
    j=t.id%12
    total=np.select([j==6,j==7],[12,16],10)
    assert (t.max_drive<=1).all() and (t.seconds>0).all() and (t.seconds<=total).all()
    complete=(t.fault==0)&(t.physical_stop==0)&(t.seconds==total)
    assert (complete==t.completed).all()
    cross=(j>=10)&(t.furthest_x>.84)&(t.lift>=np.where(j==10,.025,.04)*t.radius)
    assert (cross==t.crossed).all()
    c={'travel':t.progress>=np.array([1,1,1,0,0,1.04,1.44,2.16,1,1,1,1])[j]*.7,
       'turn':t.turn_peak>=np.select([j==3,j==4,j==7],[78,168,330],0),
       'brake_speed':(j!=2)|(t.at_brake>=.26),'brake_distance':(j!=2)|(t.brake_m<=.34),
       'brake_time':(j!=2)|(t.brake_time<=1.8),'obstacle':(j<10)|cross}
    c['travel']|=j.isin([3,4])
    if stress:
        c['travel']=np.where(j==0,(t.furthest_x>=.336)&(t.furthest_x-t.final_x>=.336),c['travel'])
        t['scenario']=t.scenario.replace({'Forward':'Reversal','Brake':'Lost command','Bend':'Push in bend'})
    for key,limit in zip(['end_xy','end_heading','path_rmse','heading_rmse','speed_rmse','rate_rmse','tail_deg','tail_speed','tail_rate'],[.20,12,.18,16,.15,.55,2.5,.075,.22]):
        c[key]=t[key]<=limit
    fail=~pd.DataFrame(c,index=t.index)
    assert (t.success==(complete&~fail.any(axis=1))).all(),(g,tag,t[t.success!=(complete&~fail.any(axis=1))].id.tolist())
    for name in ['All']+list(t.scenario.unique()):
        v=t[complete&((t.scenario==name)|(name=='All'))]
        errors.append(dict(group=g,file=tag,scope=name,completed=len(v),misses=len(v)-v.success.sum(),**fail.loc[v.index].sum().to_dict()))
    return t
def paired(g,kind,key,a,b,rng):
    assert a.index.equals(b.index)
    delta=(b.success-a.success).groupby(a.design).mean().values
    samples=rng.choice(delta,(10000,len(delta)),replace=True).mean(axis=1)*100
    low,high=np.percentile(samples,[2.5,97.5])
    both=(a.completed==1)&(b.completed==1)
    row=dict(group=g,comparison=kind,scope=key,designs=len(delta),starts=len(a),both_finished=both.sum(),
        gained=((b.success==1)&(a.success==0)).sum(),lost=((b.success==0)&(a.success==1)).sum(),
        delta_pp=100*delta.mean(),low_pp=low,high_pp=high)
    for k,t in [('a',a),('b',b)]:
        row.update({k+'_'+s:v for s,v in dict(passes=t.success.sum(),pass_pct=100*t.success.mean(),
          completed=t.completed.sum(),stops=len(t)-t.completed.sum(),fault=t.fault.sum(),physical=t.physical_stop.sum(),
          crossed=t.crossed.sum(),complete_crossed=(t.completed&t.crossed).sum(),perfect=(t.groupby('design').success.min()==1).sum()).items()})
        z=t[both]
        for col in ['end_xy','speed_rmse','peak_deg','path_rmse','tail_speed','end_heading']:
            row[k+'_'+col]=z[col].median()
        if key in ['Brake','Lost command']:
            good=both&(a.brake_time<99)&(b.brake_time<99)
            row['both_dwell']=good.sum()
            for col in ['at_brake','brake_m','brake_time']:
                v=t.loc[good if col=='brake_time' else both,col]
                row[k+'_'+col]=v.median();row[k+'_'+col+'_p95']=v.quantile(.95)
            row[k+'_distance_misses']=(t.brake_m[t.completed==1]>.34).sum()
            row[k+'_time_misses']=(t.brake_time[t.completed==1]>1.8).sum()
    rows.append(row)
def panel(g):
    table,n,fit,passed=check(g)
    rng=np.random.default_rng(spec[g][0]+410)
    old=readruns(g,'old_motion',table);new=readruns(g,'new_motion',table)
    paired(g,'primary','All',old,new,rng)
    summary.append(dict(group=g,draws=n,ready=fit,qualified=passed,assigned=n*60,starts=len(old),
        old_passes=old.success.sum(),new_passes=new.success.sum(),old_per_assigned=old.success.sum()*100/(n*60),new_per_assigned=new.success.sum()*100/(n*60)))
    for key,fields in [('scenario',routes),('load',loads),('robot',['weak','standard'])]:
        for name in fields:paired(g,'primary',name,old[old[key]==name],new[new[key]==name],rng)
    for name in loads:
        for j in routes:
            mask=(old.load==name)&(old.scenario==j)
            x=old[mask];y=new[mask]
            matrix.append(dict(group=g,load=name,task=j,n=len(x),old=x.success.sum(),new=y.success.sum(),old_stops=len(x)-x.completed.sum(),new_stops=len(y)-y.completed.sum()))
    for design,x in old.groupby('design'):
        y=new.loc[x.index]
        designs.append(dict(group=g,design=design,old=x.success.sum(),new=y.success.sum(),old_stops=len(x)-x.completed.sum(),new_stops=len(y)-y.completed.sum()))
    s=readruns(g,'old_stress',table);v=readruns(g,'new_stress',table)
    for task in ['Reversal','Lost command','Push in bend']:
        paired(g,'stress',task,s[s.scenario==task],v[v.scenario==task],rng)
    for k,x,y in [('same',new[new.scenario=='Threshold'],readruns(g,'mapped',table)),('varied',readruns(g,'varied',table),readruns(g,'varied_mapped',table))]:
        paired(g,'preview',k,x,y,rng)
    if (R/f'{g}_without.csv').exists():
        unassisted=readruns(g,'without',table)
        paired(g,'ablation','Sliding',unassisted,new.loc[unassisted.index],rng)
    print(g,len(old),'starts per version. Independent metrics and pairing verified.')
if __name__=='__main__':
    for f in ['panels','frozen']:subprocess.run(['sha256sum','--check','--quiet','results/'+f+'.sha256'],check=True)
    rows=[];summary=[];errors=[];matrix=[];designs=[]
    for group in sys.argv[1:] or ['test','gztest']:panel(group)
    for name,x in [('paired',rows),('summary',summary),('criteria',errors),('matrix',matrix),('designs',designs)]:
        pd.DataFrame(x).to_csv(R/(name+'.csv'),index=False,float_format='%.7g')
