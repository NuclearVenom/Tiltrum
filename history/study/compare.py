from dev import *
p=sample(5473,144)
def compare(params):
    print('n=',len(p))
    for name,kind,k in params:
        d=run(p,kind,k)
        print(name,((100*d.success.mean()).round(2),100*d.completed.mean().round(4)),d.groupby(p.scenario).success.mean().round(3).to_dict(), 'sat',round(d.sat_s.mean(),3),flush=True)
if __name__=='__main__':
    compare([(file,9,np.loadtxt(file+'.txt')) for file in ['first','second']])
