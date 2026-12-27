from fit import *
def collection():
    t=sample(82460,70)
    return t.iloc[::3].copy()
if __name__=='__main__':
    k=np.loadtxt('first.txt')
    k[8:10]=.053,.09
    bounds=[(3.8,14),(4.,19.),(.165,.385),(.038,.121),(.47,1.13),(0.,.08),(.145,.46),(.06,.24),(.018,.14),(0,.16)]
    stats(dev,run(dev,9,k))
    k=fit(collection(),k,bounds,9,'second.txt',sub=3,it=36,pop=3,seed=331)
    stats(dev,run(dev,9,k))
