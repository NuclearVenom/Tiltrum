"""Train only on the development panel. Targets in length units relative to the fitted scale."""
import pandas as pd, numpy as np
from sklearn.neural_network import MLPRegressor
from pathlib import Path
def development():
    b=pd.read_csv('inputs/dev_plus.csv')
    d=pd.read_csv('results/dev_observe.csv')
    b=b.set_index('id').loc[(32*d.design+d.slot).values].reset_index()
    assert np.array_equal(b.design,d.design)
    d['z']=b.ph
    d['x']=b.pd
    d['body']=b.height*b.mass/(b.mass+b.wheels)
    d['h']=b.height
    d['valid']=(d.complete==1)&(d['first']==0)&(d['second']==0)
    return d
def fit(d):
    x=d[['f'+str(i) for i in range(22)]].values
    t=d.design.values%4!=0
    mean=np.mean(x[t],axis=0);inv=1/np.std(x[t],axis=0)
    a=np.clip((x-mean)*inv,-5,5)
    y=d[['z','body']].values/d.f1.values[:,None]
    y=np.minimum(y,4.)
    net=MLPRegressor(hidden_layer_sizes=(24,12),max_iter=420,activation='relu',solver='adam',learning_rate_init=.002,
      tol=.00002,n_iter_no_change=36,random_state=217,alpha=.004).fit(a[t],y[t])
    print('iterations, sizes',net.n_iter_,t.sum(),len(t)-t.sum())
    out=net.predict(a)*d.f1.values[:,None]
    d['zp']=np.maximum(.02,out[:,0]);d['bp']=np.maximum(.02,out[:,1])
    d['xp']=(d.emptyAngle-d.loadedAngle)*(d.bp/d.f0+d.zp)
    d['hh']=d.bp*1.22
    def show(r):
        print('held-out development, n',len(r))
        for j,w in r.groupby('slot'):
            print(j,len(w),'MAE z x body mm',(1000*abs(w.z-w.zp)).mean().round(2),(1000*abs(w.x-w.xp)).mean().round(2),(1000*abs(w.body-w.bp)).mean().round(2),'p90 z mm',round(1000*abs(w.z-w.zp).quantile(.9),2),'height proxy',np.percentile((w.zp/w.hh).values,[10,50,90]).round(2))
    show(d[~t]);show(d[(~t)&(d.prior==1)])
    with open('src/MomentModel.inc','w') as dst:
        def emit(k,x):
            v=x.ravel().astype('float32')
            dst.write('static const float '+k+'['+str(len(v))+'] TW_FLASH={\n')
            for i in range(0,len(v),6):dst.write('  '+','.join('%.9ef'%j for j in v[i:i+6])+',\n')
            dst.write('};\n')
        emit('mean',mean);emit('inv',inv)
        for j,(w,b) in enumerate(zip(net.coefs_,net.intercepts_)):emit('dense'+str(j),np.column_stack([w.T,b]))
    return d
if __name__=='__main__':
    d=development()
    fit(d[d.valid].copy()).to_csv('build/pred.csv',index=False)
