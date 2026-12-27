from fit import *
def challenging():
    p=sample(994324,104)
    return p.loc[(p.scenario=='Combined stress')|((p.id%6==1)&(p.scenario!='Combined stress'))].copy()
if __name__=='__main__':
    k=np.loadtxt('second.txt')
    k[10:]=[.22,.035,.45,.28]
    bounds=[(5.,15.),(7.,18.),(.19,.38),(.045,.105),(.59,1.02),(0.,.07),(.19,.40),(.075,.19),(.08,.24),(0.,.18),(-.05,.48),(-.015,.10),(.03,.75),(.05,.61)]
    k=fit(challenging(),k,bounds,9,'third.txt',sub=3,it=30,pop=2,seed=5043)
    stats(dev,run(dev,9,k))
