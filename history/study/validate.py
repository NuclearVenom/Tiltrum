from evaluate import *
def read(name):
    return pd.read_csv(RES/(name+'.csv'),float_precision='round_trip')
def primary(data):
    return data[data.controller==LEARNING].sort_values('id').reset_index(drop=True)
def verify():
    t=read('unseen');p=read('unseen_cases')
    assert (t.groupby('id').controller.nunique()==5).all() and len(t)==17920
    assert len(p.design.unique())==512 and (p.groupby('design').scenario.nunique()==7).all()
    summary=[]
    for name in ['unseen','fine','familiar','reference','legacy','endurance','sensitivity']:
        a=read(name)
        assert not a.duplicated(['model','controller','id']).any()
        done=(a.completed==1)
        assert (a.success==(done & (a.max_x<=.75) & (a.tail_x<=.10) & (a.tail_v<=.06) & (a.tail_deg<=2))).all()
        assert np.isfinite(a[['max_x','peak_deg','rms_cmd','sat_s']]).all().all()
        assert ((a.peak_deg>35)|(a.max_x>3)|done).all()
        z=a.groupby(['model','controller'],sort=False).agg(n=('id','size'),completed=('completed','sum'),passed=('success','sum'),
            rate=('success','mean'),sat_s=('sat_s','mean'),slip_s=('slip_s','mean')).reset_index()
        z.insert(0,'panel',name)
        summary.append(z)
    pd.concat(summary).to_csv(RES/'summary.csv',index=False)
    conv=read('convergence')
    assert len(conv)==7168 and not conv.duplicated(['id','physics_ms']).any()
    assert (conv.success==((conv.completed==1)&(conv.max_x<=.75)&(conv.tail_x<=.1)&(conv.tail_v<=.06)&(conv.tail_deg<=2))).all()
    print('All recorded criteria and case counts verified. Total trials',sum(z.n.sum() for z in summary)+len(conv))
    tab=t.pivot_table(index='scenario',columns='controller',values='success',aggfunc='sum').reindex(SCENARIOS)
    tab.to_csv(RES/'by_condition.csv');print(tab)
    s=t.pivot_table(index='design',columns='controller',values='success')
    rng=np.random.default_rng(1374)
    idx=rng.integers(512,size=(10000,512))
    vals=s.values[idx].mean(axis=1)
    stats=pd.DataFrame({'controller':s.columns,'pass_rate':s.mean().values,'lower':np.quantile(vals,.025,axis=0),
       'upper':np.quantile(vals,.975,axis=0),'all_seven':(s==1).sum().values})
    stats.to_csv(RES/'intervals.csv',index=False)
    print(stats.round(5).to_string(index=False))
    i=s.columns.get_loc(LEARNING)
    for key in [STATIC,PREVIOUS]:
        delta=vals[:,i]-vals[:,s.columns.get_loc(key)]
        print('paired delta vs',key,np.quantile(delta,[.025,.975]))
    a=primary(t);b=primary(read('fine'))
    print('Half-step flags changed',abs(a.success-b.success).sum())
    print('Pitch terminations',sum(a.peak_deg>35),'completed but failed',sum(a.completed-a.success))
    print('No B update',sum(a.updates==0))
    print('Median absolute relative discrepancy',np.median(abs(a.L/a.L_reference-1)),np.median(abs(a.B/a.B_reference-1)))
    print('Pearson L B',a.L.corr(a.L_reference),a.B.corr(a.B_reference))
    ratio=p.torque/((p.mass+p.payload)*p.radius*9.81)
    bins=pd.cut(ratio,[0,.25,.35,.50,.75,2])
    by_power=a.groupby(bins,observed=True).agg(trials=('id','size'),successes=('success','sum'),passed=('success','mean'),finished=('completed','mean'))
    by_power.to_csv(RES/'by_torque.csv');print(by_power)
    print('Successful cases with drive ratio >=.5',a.loc[ratio>=.5,'success'].agg(['size','sum','mean']))
    s=read('endurance').pivot(index='id',columns='controller',values='success')
    print(s.sum(),pd.crosstab(s.iloc[:,1],s.iloc[:,2]))
    print('10s v 60s',pd.crosstab(a.success,s['One minute']))
    print('tags',a.loc[a.scenario!='Combined stress'].success.agg(['size','sum','mean']))
    print('Stable RMS velocity of passes median',a.loc[a.success==1,'tail_v'].median())
if __name__=='__main__': verify()
