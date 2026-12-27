"""Exploratory paired reanalysis. Run inside the directory containing this script."""
import numpy as np
import pandas as pd
from pathlib import Path
root=Path(__file__).resolve().parent
def read(k):
    return pd.read_csv(root/'data'/(k+'.csv'))
def save(key,table):
    pd.DataFrame(table).to_csv(root/(key+'.csv'),index=False,float_format='%.7g')
B=10000
rng=np.random.default_rng(614275)
def samples(ids,strata):
    return np.concatenate([rng.choice(np.flatnonzero(strata==q),(B,int((strata==q).sum()))) for q in np.unique(strata)],axis=1)
def interval(v):
    return dict(zip(['lo','hi'],np.quantile(v,[.025,.975])))
def read7(method):
    a=read(method+'_deploy').sort_values('id')
    ix=a.id.to_numpy().reshape(-1,7)
    assert np.all(ix==ix[:,0,None]+np.arange(7)) and np.all(ix[:,0]%7==0) and a.id.is_unique
    return ix[:,0]//7,a.success.to_numpy().reshape(-1,7)
abl=[]
ids,l=read7('length_only')
assert l.shape==(969,7) and l.sum()==6378
boot=samples(ids,np.zeros(len(ids)))
for key in ('personal','nominal','height_only','pooled'):
    ix,b=read7(key);assert np.array_equal(ix,ids)
    delta=(l-b).mean(axis=1)*100
    abl.append(dict(contrast='length_only minus '+key,n=len(ids),length=l.sum(),other=b.sum(),gained=((l-b)==1).sum(),lost=((l-b)==-1).sum(),delta_pp=delta.mean(),**interval(delta[boot].mean(1))))
save('field_contrasts',abl)
del boot
station=[]
for tag,n in [('reduced',1024),('gazebo',48)]:
    z=read(tag+'_designs');x=[];available=[]
    for arm in ('single','four'):
        d=z[z.method==arm].sort_values('design')
        assert np.array_equal(d.design.to_numpy(),np.arange(n))
        ids,score=read7(tag+'_'+arm)
        a=np.zeros((n,7),int);a[ids]=score
        eligible=d.eligible.to_numpy().astype(bool)
        assert set(np.flatnonzero(eligible))<=set(ids)
        a[~eligible]=0
        assert np.array_equal(a.sum(1),d.scheduled_credit)
        x.append(a);available.append(eligible)
    s,f=x;u,v=available
    for key,mask in [('both',u&v),('one_only',u&~v),('four_only',~u&v),('neither',~u&~v),('scheduled',np.full(n,True))]:
        a,b=s[mask],f[mask]
        station.append(dict(panel=tag,cohort=key,designs=mask.sum(),scheduled=7*mask.sum(),single=a.sum(),four=b.sum(),gained=(a>b).sum(),lost=(a<b).sum(),net=a.sum()-b.sum()))
save('qualification_decomposition',station)
robust=[];dead=[];meds=[];bydesign=[]
for g,n,nweak in [('test',320,96),('gztest',20,6)]:
    q=read(g+'_single_qualification');ids=np.sort(q.loc[q.approved==1,'design'].to_numpy())
    assert np.array_equal(q.approved,q.front*q.back)
    weak=ids>=n-nweak
    r=samples(ids,weak)
    frames=[read(g+'_'+v+'_motion').sort_values('id') for v in ('old','new')]
    for t in frames:
        assert np.array_equal(t.id.to_numpy(),(ids[:,None]*60+np.arange(60)).ravel())
        assert (t.success<=t.completed).all()
    def mat(t,k):return t[k].to_numpy().reshape(-1,60)
    o,p=frames
    gain=mat(p,'success')-mat(o,'success')
    stop=mat(o,'completed')-mat(p,'completed')
    for key,M in [('all',gain),('brake',gain[:,2::12]),('step',gain[:,11::12]),('sliding',gain[:,48:]),('nonbrake',gain[:,np.arange(60)%12!=2]),('stops',stop)]:
        v=M.mean(1)*100
        loo=(v.sum()-v)/(len(ids)-1)
        robust.append(dict(panel=g,outcome=key,n=len(ids),delta_pp=v.mean(),**interval(v[r].mean(1)),loo_min=min(loo),loo_max=max(loo),standard_n=(~weak).sum(),standard_pp=v[~weak].mean(),weak_n=weak.sum(),weak_pp=v[weak].mean()))
    for i,num in enumerate(ids):bydesign.append(dict(panel=g,design=num,stratum=('low_torque' if weak[i] else 'standard'),net=gain[i].sum(),brake=gain[i,2::12].sum(),step=gain[i,11::12].sum(),stops=stop[i].sum()))
    # Reconstruct the frozen composite brake endpoint directly from the raw exports.
    b=[t[t.id%12==2].reset_index(drop=True) for t in frames]
    def rescore(t,cutoff):
        ok=(t.completed==1)&(t.progress>=.70)&(t.at_brake>=.26)&(t.brake_m<=.34)
        for col,cap in dict(end_xy=.20,end_heading=12,path_rmse=.18,heading_rmse=16,speed_rmse=.15,rate_rmse=.55,tail_deg=2.5,tail_speed=.075,tail_rate=.22).items():ok &= t[col]<=cap
        if cutoff is not None:ok &= t.brake_time<=cutoff
        if cutoff==1.8:assert np.array_equal(ok,t.success)
        return ok.to_numpy().reshape(-1,5).astype(int)
    for cutoff in [1.2,1.5,1.8,2.1,2.4,None]:
        a,c=[rescore(t,cutoff) for t in b]
        v=(c-a).mean(1)*100
        dead.append(dict(panel=g,seconds='omitted' if cutoff is None else cutoff,n=len(ids),pairs=a.size,old=a.sum(),new=c.sum(),delta_pp=v.mean(),**interval(v[r].mean(1))))
    for k,scale in [('brake_time',1),('brake_m',100),('path_rmse',100),('at_brake',100)]:
        a,c=[t[k].to_numpy() for t in b]
        good=np.logical_and.reduce([(t.completed==1).to_numpy() for t in b])
        if k=='brake_time':good &= (a<99)&(c<99)
        d=np.where(good,(c-a)*scale,np.nan).reshape(-1,5)
        # Retain all five rows even when a paired observation is missing.
        bs=np.concatenate([np.nanmedian(d[u].reshape(len(u),-1),axis=1) for u in np.array_split(r,100)])
        assert np.isfinite(bs).all()
        meds.append(dict(panel=g,outcome=k,pairs=sum(good),old=np.median(a[good])*scale,new=np.median(c[good])*scale,old_p95=np.quantile(a[good],.95)*scale,new_p95=np.quantile(c[good],.95)*scale,median_paired_change=np.nanmedian(d),**interval(bs)))
save('cluster_sensitivity',robust);save('deadline_sensitivity',dead);save('brake_contrasts',meds);save('design_effects',bydesign)
print('Matched 969 retrospective designs, 1072 stationary draws and 18720 pairs of motion trials.')
