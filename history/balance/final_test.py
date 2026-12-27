"""Locked comparison with fresh trial seeds and 128 new synthetic chassis."""
from extend import *
FINAL=RES/'final'
FINAL.mkdir(exist_ok=True)
LAST='Radius schedule'
CONTROLLERS=NAMES+[LAST]
RANDOM='New designs'
def final_cases():
    rng=np.random.default_rng(22830457); u=rng.uniform
    rows=[]; chassis=[]
    def add(name,robot,rep):
        for sc,scene in enumerate(SCENARIOS):
            rows.append([len(rows),name,scene,rep,*case(robot,sc,rng)])
    for name,robot in {**ROBOTS,**EXTRA}.items():
        for rep in range(64): add(name,robot,rep)
        chassis.append([name,-1,*robot])
    for rep in range(128):
        h=np.exp(u(np.log(.07),np.log(.62)))
        m=np.exp(u(np.log(.40),np.log(14)))
        # Radius is deliberately sampled separately from height in the new designs.
        r=u(.032,.115)
        robot=(m,h,h*u(.35,1.15),r,m*u(.13,.32),m*9.81*r*u(.36,1.30),
                 u(1.70,3.90),u(.008,.022),rng.choice([600,900,1440,2048]))
        add(RANDOM,robot,rep)
        chassis.append([RANDOM,rep,*robot])
    pd.DataFrame(chassis,columns=['robot','rep',*PARAMS[:8],'counts']).to_csv(FINAL/'chassis.csv',index=False)
    return pd.DataFrame(rows,columns=['id','robot','scenario','rep',*PARAMS])

def all_methods(frame,sub):
    gains=json.loads(Path('gains.json').read_text())
    k=json.loads(Path('revised.json').read_text())
    a=all_results(frame,gains,k,sub)
    b=pd.DataFrame(simulate(frame[PARAMS].values,7,np.zeros(7),sub=sub)[0],columns=METRICS)
    b.insert(0,'controller',LAST)
    return pd.concat([a,pd.concat([frame[['id','robot','scenario','rep']].reset_index(drop=True),b],axis=1)],ignore_index=True)
def replay(frame,trial,name):
    p=frame.loc[frame.id==trial,PARAMS].iloc[0].values
    k=[*json.loads(Path('gains.json').read_text()).values(),json.loads(Path('revised.json').read_text()),[0.]*7]
    i=CONTROLLERS.index(name)
    return simulate(p,[0,1,2,3,4,5,6,6,7][i],k[i],trace=True)

def report(df):
    for key,sub in [('named',df[df.robot!=RANDOM]),('novel',df[df.robot==RANDOM])]:
        summary=sub.groupby('controller',sort=False).agg(n=('id','size'),completed=('completed','sum'),
            success=('success','sum'),falls=('peak_deg',lambda s:(s>35).sum()),
            runaway=('max_x',lambda s:(s>3).sum()),success_rate=('success','mean'),
            median_travel_m=('max_x','median'),mean_saturation_s=('sat_s','mean'))
        print(key,summary.round(4).to_string(),sep='\n',flush=True)
        summary.to_csv(FINAL/f'{key}.csv')
    for group in ['robot','scenario']:
        src=df if group=='robot' else df[df.robot!=RANDOM]
        tab=src.pivot_table(index=group,columns='controller',values='success')[CONTROLLERS]
        tab.to_csv(FINAL/f'by_{group}.csv')
        print((100*tab).round(1).to_string(),flush=True)
    df.groupby(['robot','scenario','controller'],sort=False).agg(n=('id','size'),completed=('completed','sum'),
            success=('success','sum'),falls=('peak_deg',lambda s:(s>35).sum())).to_csv(FINAL/'breakdown.csv')

def run_final():
    f=final_cases(); f.to_csv(FINAL/'test_cases.csv',index=False)
    df=all_methods(f,5)
    assert len(df)==40320 and df.success.sum()>0
    df.to_csv(FINAL/'outcomes.csv',index=False,float_format='%.10g')
    report(df)
    fine=all_methods(f,10)
    assert (fine.id==df.id).all() and (fine.controller==df.controller).all()
    fine.to_csv(FINAL/'half_step.csv',index=False,float_format='%.10g')
    joint=(df.completed==1)&(fine.completed==1)
    conv=df[['controller','robot','id','success']].copy()
    conv['panel']=np.where(conv.robot==RANDOM,'novel','named')
    conv['fine']=fine.success
    conv['changes']=abs(fine.success-df.success)
    conv['angular_delta']=abs(fine.peak_deg-df.peak_deg)[joint]
    conv['travel_delta']=abs(fine.max_x-df.max_x)[joint]
    tb=conv.groupby(['panel','controller'],sort=False).agg(n=('id','size'),changes=('changes','sum'),
        main_success=('success','sum'),fine_success=('fine','sum'),median_deg=('angular_delta','median'),
        median_m=('travel_delta','median'))
    print(tb.to_string()); tb.to_csv(FINAL/'convergence.csv')

if __name__=='__main__': run_final()
