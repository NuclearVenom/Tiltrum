from compare import *
def read(s):return read_csv(RES/f'{s}.csv')
def paired(q,name):
    table=q.pivot(index='id',columns='method',values='success')
    grouped=q.pivot_table(index='design',columns='method',values='success')
    rng=np.random.default_rng(3138106)
    n=len(grouped)
    mc=np.concatenate([grouped.values[rng.integers(n,size=(500,n))].mean(axis=1) for _ in range(20)])
    data=[]
    ix=grouped.columns.get_loc(FULL)
    for j,k in enumerate(grouped.columns):
        lo,hi=np.quantile(mc[:,j],[.025,.975])
        left,right=np.quantile(mc[:,ix]-mc[:,j],[.025,.975])
        data.append([name,k,grouped[k].mean(),lo,hi,(grouped[k]==1).sum(),(table[FULL]>table[k]).sum(),
                    (table[FULL]<table[k]).sum(),(grouped[FULL]-grouped[k]).mean(),left,right])
    return data
def warnings(a,name,method):
    f=a.peak_deg>35
    alert=a.first_alarm>=0
    before=a.prior_warning==1
    lead=a[f&(a.alarm_lead>0)].alarm_lead
    return dict(study=name,method=method,trials=len(a),falls=f.sum(),
        warned_falls=(f&alert).sum(),prior_100_500ms=(f&before).sum(),
        active_at_fall=(f&(a.alarm_lead>0)).sum(),median_lead=lead.median(),
        p10_lead=lead.quantile(.1),p90_lead=lead.quantile(.9),tilt_lead=a[f].tilt_lead.median(),
        nonfalls=(~f).sum(),other_alerts=(~f&alert).sum(),successful_alerts=(alert&(a.success==1)).sum(),
        precision=(f&alert).sum()/alert.sum(),other_rate=(~f&alert).sum()/(~f).sum())
def main():
    p=read('cases')
    assert len(p)==N*7 and p.design.nunique()==N and p.groupby('design').scenario.nunique().eq(7).all()
    assert np.array_equal(p[PARAMS].values,sample(FRESH_SEED,N)[PARAMS].values)
    groups={'main':N,'replication':1024,'half_step':N,'derated':512,'minute':256,'fine':256,'slick':512,'loose':512,'stronger':512,'latency':N,'sized':N}
    tables=[]; estimates=[]; diagnostics=[]; eps=0
    for name,count in groups.items():
        q=read(name)
        assert q.method.nunique()==(3 if name=='main' else 2)
        assert not q.duplicated(['method','id']).any() and q.groupby('id').method.nunique().eq(q.method.nunique()).all()
        assert q.id.nunique()==count*7
        assert q[['seconds','max_x','peak_deg','rms_cmd','voltage_s','contacts','approach_J']].notna().all().all()
        assert ((q.success==1)==(q.completed.eq(1) & q.max_x.le(.75) & q.tail_v.le(.06) & q.tail_x.le(.10) & q.tail_deg.le(2))).all()
        assert (q.completed.eq(1) | q.max_x.gt(3) | q.peak_deg.gt(35)).all()
        assert q.voltage_s.le(q.seconds+1e-7).all()
        z=q.groupby('method',sort=False).agg(n=('id','size'),completed=('completed','sum'),passed=('success','sum'),
           rate=('success','mean'),falls=('peak_deg',lambda s:(s>35).sum()),peak_median_m=('max_x','median'),
           voltage_s=('voltage_s','mean'),command_saturation_s=('sat_s','mean'),slip_s=('slip_s','mean'),
           engagements=('contacts','mean'),approach_J=('approach_J','mean'),rms_drive=('rms_cmd','mean')).reset_index()
        z.insert(0,'study',name);tables.append(z)
        estimates.extend(paired(q,name))
        for k in [BASE,FULL]:
            a=q[q.method==k]
            if a.first_alarm.notna().all():
                assert (a.first_alarm.lt(0)==a.alarm_s.eq(0)).all()
                assert (a.alarm_s<=a.seconds).all()
                diagnostics.append(warnings(a,name,k))
        eps+=len(q)
    print('Matched settings and scoring verified for',eps,'runs')
    df=pd.concat(tables,ignore_index=True)
    df.to_csv(RES/'summary.csv',index=False)
    print(df.round(5).to_string(index=False))
    ci=pd.DataFrame(estimates,columns='study method pass_rate low high all7 gained lost net_change change_low change_high'.split())
    ci.to_csv(RES/'paired.csv',index=False)
    print(ci.round(5).to_string(index=False))
    di=pd.DataFrame(diagnostics)
    di.to_csv(RES/'warnings.csv',index=False)
    print(di.round(5).to_string(index=False))
    m=read('main')
    t=m.pivot_table(index='scenario',columns='method',values='success',aggfunc='sum').reindex(SCENARIOS)
    t.to_csv(RES/'by_condition.csv')
    print(t.to_string())
    rate=m.pivot(index='id',columns='method',values='success')
    r=p.torque/(9.81*(p.mass+p.payload)*p.radius)
    bins=pd.cut(r,[0,.25,.35,.5,.75,2.])
    b=rate.groupby(bins,observed=True).sum()
    b.insert(0,'trials',bins.value_counts(sort=False))
    b.to_csv(RES/'by_drive.csv')
    print(b.to_string())
    print('At least 0.5',rate[r>=.5].sum().to_dict(),sum(r>=.5))
    f=read('half_step')
    z=f.pivot(index='id',columns='method',values='success')
    print('Changed flags at half step',(z-rate[z.columns]).abs().sum().to_dict())
    print('Paired fall outcomes',pd.crosstab(m[m.method==BASE].set_index('id').peak_deg.gt(35),m[m.method==FULL].set_index('id').peak_deg.gt(35)))
    # Check the preceding controller's unmodified command stream end to end.
    q=p.iloc[::17]
    base=m[m.method==BASE].set_index('id').loc[q.id]
    assert np.allclose(base[METRICS[:24]],run(q,16)[METRICS[:24]],rtol=1.e-8,atol=1.e-10,equal_nan=True)
    print('Monitor-only check against predictive on',len(q),'complete trajectories passed')
if __name__=='__main__':main()
