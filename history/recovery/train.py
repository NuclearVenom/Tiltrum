"""Optional coefficient search for the recovery intervention."""
from cases import *
def search(p,initial,bounds,out,steps=19,sub=2,seed=752,pop=2):
    tm=time.monotonic()
    def objective(x):
        trials=simulate(p[PARAMS].values,21,np.atleast_2d(x.T),10,sub)
        def m(c):return trials[:,:,METRICS.index(c)]
        def cap(y): return np.minimum(np.nan_to_num(y,nan=2.),2.)
        loss=2*(1-m('success'))+1.9*(1-m('completed'))+.14*m('loss')+.16*cap(m('tail_v')/.06)+.16*cap(m('tail_x')/.1)+.1*cap(m('voltage_s'))+.03*cap(m('slip_s')*5)
        return loss.mean(1)
    def update(x,convergence):
        print(round(time.monotonic()-tm,1),np.round(x,4),flush=True)
        np.savetxt(out,x)
    res=differential_evolution(objective,bounds,x0=initial,seed=seed,popsize=pop,maxiter=steps,tol=1.e-4,polish=False,
                vectorized=True,updating='deferred',callback=update)
    print('end',res.fun)
    return res.x
