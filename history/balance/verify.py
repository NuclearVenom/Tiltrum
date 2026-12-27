"""Check grouping, criteria, float controller and uncertainty from sampling new designs."""
from final_test import *
f=pd.read_csv(FINAL/'test_cases.csv',float_precision='round_trip')
df=pd.read_csv(FINAL/'outcomes.csv')
assert df.shape[0]==9*len(f)==40320 and not df.duplicated(['id','controller']).any()
assert (df.groupby('id').controller.nunique()==9).all()
assert (df.success==((df.completed==1)&(df.max_x<=.75)&(df.tail_deg<=2)&(df.tail_v<=.06)&(df.tail_x<=.1))).all()
print("All nine methods ran on all 4480 cases. All pass flags match the recorded criteria.")
extra=pd.DataFrame(simulate(f[PARAMS].values,8,np.zeros(7))[0],columns=METRICS)
flt=pd.concat([f[['id','robot','scenario','rep']],extra],axis=1)
flt.to_csv(FINAL/'guard_float.csv',index=False,float_format='%.10g')
ref=df[df.controller==REVISED].reset_index(drop=True)
assert (flt.id==ref.id).all()
for subset in [f.robot!=RANDOM,f.robot==RANDOM]:
    print('Retuned guard float32',int(flt[subset].success.sum()),'/',int(subset.sum()),
        'changed flags',int((ref[subset].success!=flt[subset].success).sum()))
# Bootstrap whole designs as the seven conditions on a design are related.
nd=df[df.robot==RANDOM]
scores=nd.groupby(['rep','controller']).success.mean().unstack()[CONTROLLERS]
assert scores.shape==(128,9)
rng=np.random.default_rng(65150)
samples=rng.integers(len(scores),size=(10000,len(scores)))
means=scores.values[samples].mean(axis=1)
ci=pd.DataFrame({'method':CONTROLLERS,'rate':scores.mean().values,
    'q025':np.quantile(means,.025,axis=0),'q975':np.quantile(means,.975,axis=0),
    'all_pass':(scores==1).sum().values,'none_pass':(scores==0).sum().values})
ci.to_csv(FINAL/'design_uncertainty.csv',index=False)
print(ci.round(4).to_string(index=False))
print("Paired difference, revised minus radius",np.quantile(means[:,-2]-means[:,-1],[.025,.975]))
for method in (REVISED,LAST):
    tab=nd[nd.controller==method].groupby('scenario').success.sum()
    print(method,tab.to_dict())
