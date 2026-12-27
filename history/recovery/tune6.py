from train import *
p=sample(414172,420)
r=run(p,23,sub=3)
hard=(r.success==0)&(r.seconds>3)
close=(r.success==1)&((r.max_x>.33)|(r.tail_v>.038)|(r.min_margin<0))
q=p[hard|close].sample(frac=1,random_state=10).iloc[:185]
p=pd.concat([q,p[~p.index.isin(q.index)].sample(56,random_state=809)]).reset_index(drop=True)
a=[12,.44,.19,1.25,.025,.10,.75,.88,.08,.048,-.12,.044,.52,-.04]
bounds=[(8,19),(.24,.72),(0,.47),(.65,2.8),(.012,.063),(0,.36),(.32,.94),(.55,1.025),(-.21,.5),(-.05,.11),(-.29,-.03),(-.02,.13),(-.45,1.45),(-.88,.32)]
search(p,a,bounds,'fit6.txt',steps=16,sub=3,seed=41795)
