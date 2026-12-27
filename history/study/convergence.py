"""Resolve backlash impacts with smaller time steps on all test cases."""
from validate import *
p=read('unseen_cases')
a=primary(read('unseen'))
b=primary(read('fine'))
cols=['id','design','scenario']
finer=[]
for sub in (20,40):
    t=run(p,11,sub=sub)
    print(5/sub,'ms',int(t.success.sum()),t.success.mean(),t.slip_s.mean(),t.contacts.mean(),flush=True)
    print('Changes since preceding time step',abs(t.success-b.success).sum(),flush=True)
    b=t
    t.insert(0,'physics_ms',5/sub)
    finer.append(pd.concat([p[cols],t],axis=1))
table(finer,'convergence.csv')
