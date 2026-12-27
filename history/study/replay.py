"""Generate the exact sensor inputs to the embedded controller for emulation."""
from evaluate import *
def play(frame,i,method=LEARNING):
    p=frame.loc[frame.id==i,PARAMS].values
    a=simulate(p,policies[method],gains(method),trace=True)
    a['theta_rad']=np.deg2rad(a.estimate_deg)
    return a
if __name__=='__main__':
    f=pd.read_csv(RES/'unseen_cases.csv',float_precision='round_trip')
    for i in [0,8,16,24,32,40,48,55,90,125,167,321]:
        tr=play(f,i)
        tr.to_csv(RES/f'replay_{i}.csv',index=False)
