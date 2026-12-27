from cases import *
def get_trace(p,i,kind=16,k=None):
    if k is None:k=np.zeros(14)
    t=simulate(p.loc[p.id==i,PARAMS].values,kind,k,trace=True)
    t['theta_rad']=np.deg2rad(t.estimate_deg)
    return t
def traces(p):
    for i in [0,8,16,24,32,40,48,55,90,125,167,321]:
        t=get_trace(p,i)
        t.to_csv(RES/f'replay_{i}.csv',index=False)
if __name__=='__main__':
    p=pd.read_csv(RES/'cases.csv',float_precision='round_trip')
    traces(p)
    for i in [0,8,16,24,32,40,48,55,90,125,167,321]:
        get_trace(p,i,17).to_csv(RES/f'satplay_{i}.csv',index=False)
