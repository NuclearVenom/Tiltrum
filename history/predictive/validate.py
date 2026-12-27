from compare import *
def read(s):return read_csv(RES/f'{s}.csv')
def paired(q,name):
    table=q.pivot(index='id',columns='method',values='success')
    grouped=q.pivot_table(index='design',columns='method',values='success')
    rng=np.random.default_rng(3138106)
    n=len(grouped)
    # Shared draws resample designs rather than treating seven trials as independent.
    mc=np.concatenate([grouped.values[rng.integers(n,size=(500,n))].mean(axis=1) for _ in range(20)])
    data=[]
    ix=grouped.columns.get_loc(FULL)
    for j,k in enumerate(grouped.columns):
        lo,hi=np.quantile(mc[:,j],[.025,.975])
        left,right=np.quantile(mc[:,ix]-mc[:,j],[.025,.975])
        data.append([name,k,grouped[k].mean(),lo,hi,(grouped[k]==1).sum(),(table[FULL]>table[k]).sum(),
                    (table[FULL]<table[k]).sum(),(grouped[FULL]-grouped[k]).mean(),left,right])
    return data
def main():
    p=read('cases')
    assert len(p)==7168 and p.design.nunique()==1024 and p.groupby('design').scenario.nunique().eq(7).all()
    cases=['main','replication','half_step','derated','minute','fine','fine2','tight','loose','stronger']
    tables=[]; estimates=[]; eps=0
    for name in cases:
        q=read(name)
        if name in ['loose','tight']:
            q=pd.concat([q,read(name+'_saturation')],ignore_index=True)
        assert not q.duplicated(['method','id']).any() and q.groupby('id').method.nunique().eq(q.method.nunique()).all()
        assert q[['seconds','max_x','peak_deg','rms_cmd','voltage_s','contacts','approach_J']].notna().all().all()
        assert ((q.success==1)==(q.completed.eq(1) & q.max_x.le(.75) & q.tail_v.le(.06) & q.tail_x.le(.10) & q.tail_deg.le(2))).all()
        assert (q.completed.eq(1) | q.max_x.gt(3) | q.peak_deg.gt(35)).all()
        assert q.voltage_s.le(q.seconds+1e-7).all()
        z=q.groupby('method',sort=False).agg(n=('id','size'),completed=('completed','sum'),passed=('success','sum'),
           rate=('success','mean'),falls=('peak_deg',lambda s:(s>35).sum()),peak_median_m=('max_x','median'),
           voltage_s=('voltage_s','mean'),command_saturation_s=('sat_s','mean'),slip_s=('slip_s','mean'),
           engagements=('contacts','mean'),approach_J=('approach_J','mean'),rms_drive=('rms_cmd','mean')).reset_index()
        z.insert(0,'study',name);tables.append(z)
        if name in ['main','loose','tight','derated','half_step']: estimates.extend(paired(q,name))
        eps+=len(q)
    print('Matched settings and scoring verified for',eps,'runs')
    df=pd.concat(tables,ignore_index=True)
    df.to_csv(RES/'summary.csv',index=False)
    print(df.loc[df.study.eq('main')].round(5).to_string(index=False))
    ci=pd.DataFrame(estimates,columns='study method pass_rate low high all7 gained lost net_change change_low change_high'.split())
    ci.to_csv(RES/'paired.csv',index=False)
    print(ci.round(5).to_string(index=False))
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
    print('Other than combined stress',rate[p.scenario.ne('Combined stress')].sum().to_dict())
    f=read('half_step')
    z=f.pivot(index='id',columns='method',values='success')
    print('Changed flags at half step',(z-rate[z.columns]).abs().sum().to_dict())
    print('Paired one-minute vs 10s',pd.crosstab(rate[FULL],read('minute').query('method==@FULL').set_index('id').success))
    for method in [FULL,SAT,BASE]:
        a=m.query('method==@method')
        print(method,'voltage limited fraction',a.voltage_s.sum()/a.seconds.sum(),'recontacts per second',a.contacts.sum()/a.seconds.sum())
    for method,name in [(FULL,'avr'),(SAT,'avr_sat')]:
        if not (RES/(name+'.txt')).exists():
            print('No AVR replay record for',method)
            continue
        raw=(RES/(name+'.txt')).read_text()
        record=json.loads(raw[raw.index('{'):])
        assert record['max_abs_output_error']<.00001 and record['max_cycles']<80000
        print(method,record)
if __name__=='__main__':main()
