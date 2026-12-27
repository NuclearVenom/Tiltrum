"""Run all locked hold-out comparisons. No training or case filtering here."""
from cases import *
from timings import traces
BASE='Previous online ID'
FULL='Predictive'
SAT='Saturation only'
GEAR='Backlash only'
KIND={BASE:11,FULL:16,SAT:17,GEAR:18}
FRESH_SEED=347851960
def read_csv(file):
    return pd.read_csv(file,float_precision='round_trip')
def suite(p,name,policies=(BASE,FULL),sub=5,duration=10,drop=False):
    result=[]
    for key in policies:
        kind=KIND[key] if not drop else {BASE:13,FULL:20}[key]
        d=run(p,kind,sub=sub,duration=duration)
        print(name,key,len(p),int(d.success.sum()),'pass %.3f %%, complete %.3f %%, limited %.3fs, engagements %.2f'%
            (d.success.mean()*100,d.completed.mean()*100,d.voltage_s.mean(),d.contacts.mean()),flush=True)
        d.insert(0,'method',key)
        result.append(pd.concat([p[['id','robot','design','scenario']],d],axis=1))
    data=pd.concat(result,ignore_index=True)
    data.to_csv(RES/f'{name}.csv',index=False,float_format='%.10g')
    return data
def main():
    # The previous 512-design data are used for replication only.
    old=read_csv('previous_cases.csv')
    p=sample(FRESH_SEED,1024)
    p.to_csv(RES/'cases.csv',index=False)
    traces(p)
    suite(p,'main',[BASE,FULL,SAT,GEAR])
    suite(old,'replication')
    suite(p,'half_step',sub=10)
    suite(p,'derated',drop=True)
    # The first 256 draws form the subset for longer and higher-cost reruns.
    subset=p[p.design<256].copy()
    suite(subset,'minute',duration=60)
    suite(subset,'fine',sub=20)
    suite(subset,'fine2',sub=40)
    # Physical sensitivity. Keep all other case attributes unchanged.
    for name in ['tight','loose','stronger']:
        q=p.copy()
        if name=='tight': q.lash=0
        if name=='loose': q.lash=q.lash*2
        if name=='stronger': q.torque*=1.3
        suite(q,name)
if __name__=='__main__':main()
