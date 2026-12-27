"""Secondary tests of gear compensation and clearance estimation on identical trials."""
from compare import *
from timings import get_trace
if __name__=='__main__':
    p=read_csv(RES/'cases.csv')
    # Compare the same predictive saturation controller with gear support disabled.
    for scale,label in [(2,'loose'),(0,'tight')]:
        q=p.copy(); q.lash*=scale
        suite(q,label+'_saturation',[SAT])
    rows=[]
    # Estimate which flank is next using only the controller state, then compare
    # against simulated play. Check sensor cadence at 200 Hz.
    for i in range(0,len(p),23):
        t=get_trace(p,i)
        h=.5*p.loc[i,'lash']/D
        actual=t.gap_deg.to_numpy()/h
        est=t.play.to_numpy()
        mask=(np.abs(actual)>.95)
        if len(t)<5: continue
        rows.append([i,len(t),sum(mask),sum((actual*est>0)&mask),np.mean(abs(actual-est)),np.mean(abs(actual))])
    d=pd.DataFrame(rows,columns=['id','n','near_flank','match','mae','center_error'])
    d.to_csv(RES/'clearance_check.csv',index=False)
    print('Estimated flank match',d.match.sum()/d.near_flank.sum(), 'mean absolute position discrepancy',np.average(d.mae,weights=d.n))
