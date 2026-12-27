"""Reproduce the manuscript's secondary exclusions. Run with the extracted mobility-study folder as argument."""
from pathlib import Path
import numpy as np, csv, sys
base=Path(sys.argv[1])/'results'
def rows(p):
    with p.open(newline='') as f:return list(csv.DictReader(f))
def seq(panel,suffix):
    return rows(base/(panel+'_'+suffix+'.csv'))
def array(panel,version):
    data=seq(panel,version+'_motion')
    idx=np.array([int(i['id']) for i in data]).reshape(-1,60)
    assert np.all(idx%60==np.arange(60)) and np.all(idx//60==idx[:,0:1]//60)
    assert len(np.unique(idx))==idx.size
    passed=np.array([int(i['success']) for i in data]).reshape(idx.shape)
    stop=np.array([1-int(i['completed']) for i in data]).reshape(idx.shape)
    return idx,passed,stop
rng=np.random.default_rng(63117)
out=[]; total=0
for g in ['test','gztest']:
    ix,a,sa=array(g,'old'); iy,b,sb=array(g,'new')
    assert np.array_equal(ix,iy)
    n=len(a)
    r=rng.integers(n,size=(10000,n))
    for label,mask in [('all',np.ones(60,bool)),('excluding_brake',np.arange(60)%12!=2),('excluding_sill',np.arange(60)%12!=11)]:
        for metric,x,y in [('pass',a,b),('stop',sa,sb)]:
            u=x[:,mask];v=y[:,mask];d=(v-u).mean(1)*100
            lo,hi=np.percentile(d[r].mean(1),[2.5,97.5])
            out.append([g,label,metric,n,u.size,u.sum(),v.sum(),round(d.mean(),5),round(lo,5),round(hi,5),sum(d>0),sum(d==0),sum(d<0)])
    for k in rows(base/'paired.csv'):
        if k['group']!=g or k['comparison']!='primary': continue
        ss=['Forward','Reverse','Brake','Pivot90','Pivot180','Bend','Circle','Eight','Uphill','Downhill','Bump','Threshold']
        loads=['Empty','Low','High','Offset','Sliding']
        def sel(s):
            if s=='All':return np.ones(60,bool)
            if s in ss:return np.arange(60)%12==ss.index(s)
            if s in loads:return np.arange(60)//12==loads.index(s)
        m=sel(k['scope'])
        if m is None: continue
        for pre,arr,stop in [('a',a,sa),('b',b,sb)]:
            assert int(k[pre+'_passes'])==arr[:,m].sum() and int(k[pre+'_stops'])==stop[:,m].sum()
        assert int(k['gained'])==((b-a)[:,m]>0).sum() and int(k['lost'])==((b-a)[:,m]<0).sum()
    total+=a.size+b.size
    for name,count in [('old_stress',15),('new_stress',15),('mapped',5),('varied',5),('varied_mapped',5),('without',12)]:
        assert len(seq(g,name))==n*count
        total+=n*count
assert total==55224
with open('sensitivity.csv','w') as f:
    w=csv.writer(f);w.writerow('panel,subset,metric,designs,starts,old,new,delta_pp,low_pp,high_pp,more,equal,fewer'.split(','));w.writerows(out)
print('Checked the 12 tasks and 5 loads. Rows across arms and supplementary tests:',total)
