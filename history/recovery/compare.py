"""Locked paired simulations. See README for seeds and test protocol."""
from cases import *
BASE='Predictive'
FULL='Recovery'
SAT='Saturation only'
KIND={BASE:23,FULL:22,SAT:17}
FRESH_SEED=1827946501
N=1536
def read_csv(file):
    return pd.read_csv(file,float_precision='round_trip')
def suite(p,name,policies=(BASE,FULL),sub=5,duration=10,drop=False):
    result=[]
    for key in policies:
        kind=KIND[key] if not drop else {BASE:20,FULL:24}[key]
        d=run(p,kind,sub=sub,duration=duration)
        print(name,key,len(p),int(d.success.sum()),'pass %.3f %%, complete %.3f %%, limited %.3fs, engagements %.2f'%
            (d.success.mean()*100,d.completed.mean()*100,d.voltage_s.mean(),d.contacts.mean()),flush=True)
        if kind<21:d.loc[:,METRICS[METRICS.index('min_margin'):]]=np.nan
        d.insert(0,'method',key)
        result.append(pd.concat([p[['id','robot','design','scenario']],d],axis=1))
    data=pd.concat(result,ignore_index=True)
    data.to_csv(RES/f'{name}.csv',index=False,float_format='%.10g')
    return data
def main():
    p=sample(FRESH_SEED,N)
    p.to_csv(RES/'cases.csv',index=False)
    suite(p,'main',[BASE,FULL,SAT])
    suite(read_csv('previous_cases.csv'),'replication')
    suite(p,'half_step',sub=10)
    subset=p[p.design<256].copy()
    suite(subset,'minute',duration=60)
    suite(subset,'fine',sub=20)
    s=p[p.design<512].copy()
    suite(s,'derated',drop=True)
    for name in ['loose','slick','stronger']:
        q=s.copy()
        if name=='loose':q.lash*=2
        if name=='slick':q.grip*=.60
        if name=='stronger':q.torque*=1.3
        suite(q,name)
if __name__=='__main__':main()
