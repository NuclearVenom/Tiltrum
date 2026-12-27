from cases import *
def get_trace(p,i,kind=22,k=None):
    if k is None:k=np.zeros(14)
    t=simulate(p.loc[p.id==i,PARAMS].values,kind,k,trace=True)
    t['theta_rad']=np.deg2rad(t.estimate_deg)
    return t
if __name__=='__main__':
    p=pd.read_csv(RES/'cases.csv',float_precision='round_trip')
    a=pd.read_csv(RES/'main.csv').query("method=='Recovery'")
    ids=[0,8,16,24,32,40,48,55,90,125,167,321]
    ids+=list(a.loc[a.first_alarm>=0,'id'].iloc[:8])
    for old in RES.glob('replay_*.csv'): old.unlink()
    for i in dict.fromkeys(ids):
        t=get_trace(p,i)
        t[['t','theta_rad','gyro','encoder_v','odom','cmd','margin','pressure','warning']].to_csv(RES/f'replay_{i}.csv',index=False)
