"""Second study. The first six chassis informed design changes.
Fit on an expanded random training distribution. Compare on new random trials."""
from bench import *
OUT=RES/'followup'
OUT.mkdir(exist_ok=True)
REVISED='Retuned guard'
NAMES=METHODS+[REVISED]
EXTRA={'Long boom': (5.2,.59,.30,.093,1.15,4.7,3.0,.016,1440),
       'Short wide':(1.3,.095,.135,.042,.31,.61,2.0,.011,880)}
def training2():
    rng=np.random.default_rng(459796); u=rng.uniform
    rows=[]
    for i in range(152):
        h=np.exp(u(np.log(.072),np.log(.64)))
        m=np.exp(u(np.log(.38),np.log(15)))
        r=np.clip(u(.13,.52)*h,.031,.12)
        if i%4==0: h=u(.43,.64); r=u(.068,.112)
        body=(m,h,h*u(.38,1.02),r,m*u(.16,.30),m*9.81*r*u(.34,1.26),
              u(1.85,3.9),u(.008,.021),rng.choice([720,1024,1440,2048]))
        rows.append(case(body,[2,0,5,1,4,6,3,2,6,4,3][i%11],rng))
    return np.array(rows)

def refit():
    p=training2()
    pd.DataFrame(p,columns=PARAMS).to_csv(OUT/'training.csv',index=False)
    def score(x):
        pts=np.atleast_2d(x.T)
        k=np.zeros((len(pts),7))
        k[:,:5]=np.exp(pts)
        arr=simulate(p,6,k,8,3)
        loss=arr[:,:,METRICS.index('loss')]
        return loss.mean(1)+.16*np.sort(loss,axis=1)[:,-30:].mean(1)
    bounds=[(3.,24),(.42,3.6),(.36,4.4),(.25,5.5),(.11,4.)]
    def progress(x,convergence): print(np.round(np.exp(x),3),flush=True)
    de=differential_evolution(score,np.log(bounds),seed=304,popsize=6,maxiter=36,
              tol=.0008,updating='deferred',polish=False,vectorized=True,
              x0=np.log([10.,1.7,1.45,1.6,.68]),callback=progress)
    k=np.r_[np.exp(de.x),0.,0.]
    print("Second-stage design",k,"cost",de.fun)
    Path('revised.json').write_text(json.dumps(list(k),indent=2)+'\n')
    return k

def holdout():
    rng=np.random.default_rng(52741220)
    rows=[]
    for name,robot in {**ROBOTS,**EXTRA}.items():
        for sc,scene in enumerate(SCENARIOS):
            for rep in range(64):
                rows.append([len(rows),name,scene,rep,*case(robot,sc,rng)])
    return pd.DataFrame(rows,columns=['id','robot','scenario','rep',*PARAMS])

def all_results(frame,gains,k,sub=5):
    a=evaluate(frame,gains,sub)
    b=pd.DataFrame(simulate(frame[PARAMS].values,6,k,sub=sub)[0],columns=METRICS)
    b.insert(0,'controller',REVISED)
    return pd.concat([a,pd.concat([frame[['id','robot','scenario','rep']].reset_index(drop=True),b],axis=1)],ignore_index=True)

def run(k):
    gains=json.loads(Path('gains.json').read_text())
    f=holdout(); f.to_csv(OUT/'test_cases.csv',index=False)
    df=all_results(f,gains,k)
    df.to_csv(OUT/'outcomes.csv',index=False,float_format='%.10g')
    summary=df.groupby('controller',sort=False).agg(n=('id','size'),completed=('completed','sum'),
         success=('success','sum'),falls=('peak_deg',lambda s:(s>35).sum()),
         runaway=('max_x',lambda s:(s>3).sum()),success_rate=('success','mean'),
         median_travel_m=('max_x','median'),mean_saturation_s=('sat_s','mean'))
    print(summary.round(4).to_string())
    summary.to_csv(OUT/'summary.csv')
    for group in ['robot','scenario']:
        tab=df.pivot_table(index=group,columns='controller',values='success')[NAMES]
        tab.to_csv(OUT/f'by_{group}.csv')
        print((100*tab).round(1).to_string())
    # Repeat all trials, including the less smooth adaptive RLS, at half the time step.
    fine=all_results(f,gains,k,10)
    assert (fine.id==df.id).all() and (fine.controller==df.controller).all()
    fine.to_csv(OUT/'half_step.csv',index=False,float_format='%.10g')
    joint=(df.completed==1)&(fine.completed==1)
    conv=df[['controller','id','success']].copy()
    conv['fine']=fine.success
    conv['changes']=abs(fine.success-df.success)
    conv['angular_delta']=abs(fine.peak_deg-df.peak_deg)[joint]
    conv['travel_delta']=abs(fine.max_x-df.max_x)[joint]
    tb=conv.groupby('controller',sort=False).agg(n=('id','size'),changes=('changes','sum'),fine_success=('fine','sum'),
               median_deg=('angular_delta','median'),median_m=('travel_delta','median'))
    print(tb.to_string()); tb.to_csv(OUT/'convergence.csv')

if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--tune',action='store_true',help='Fit revision then evaluate')
    ap.add_argument('--train-only',action='store_true')
    args=ap.parse_args()
    k=refit() if args.tune or args.train_only else json.loads(Path('revised.json').read_text())
    if not args.train_only: run(k)
