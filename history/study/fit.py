from dev import *
def train():
    t=sample(17311,31)
    return t.iloc[::2].copy()

def fit(p,start,bounds,kind,out,sub=2,it=24,pop=3,seed=116):
    t=time.monotonic()
    def obj(x):
        k=np.atleast_2d(x.T)
        kk=np.tile(start,(len(k),1))
        kk[:,:len(bounds)]=k
        a=simulate(p[PARAMS].values,kind,kk,9,sub)
        sat=lambda z:np.minimum(3.,np.nan_to_num(z,nan=3.))
        score=.55*a[:,:,11]+1.7*(1-a[:,:,1])+sat(a[:,:,5]/2)*.4+sat(a[:,:,6]/.06)*.68+sat(a[:,:,7]/.10)*.34
        return score.mean(axis=1)
    def log(x,convergence):
        print(round(time.monotonic()-t,1),np.round(x,4),flush=True)
        np.savetxt(out,np.r_[x,start[len(x):]])
    r=differential_evolution(obj,bounds,x0=start[:len(bounds)],seed=seed,popsize=pop,maxiter=it,
      tol=.0004,polish=False,vectorized=True,updating='deferred',callback=log)
    print('score',r.fun)
    return np.r_[r.x,start[len(bounds):]]
if __name__=='__main__':
    bounds=[(1.5,10),(2.,13.),(.14,.38),(.025,.14),(.25,1.15),(0.,.12),(.11,.41),(.05,.22)]
    k=fit(train(),start,bounds,9,'first.txt')
    stats(dev,run(dev,9,k))
