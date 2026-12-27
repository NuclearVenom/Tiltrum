"""Global gains selected on development data. No held-out input is read."""
import numpy as np
from scipy.linalg import expm,solve_discrete_are
from pathlib import Path
import os,subprocess,csv,sys
from io import StringIO
rng=np.random.default_rng(328974)
def lqr(v):
    # States: position, velocity, pitch, pitch rate, integral of position, lagged command.
    # Model on level ground, small angles. Feed the realized common command to the lag.
    L,b,a,tau=v[5:9];A=np.zeros((7,7))
    A[0,1]=A[2,3]=A[4,0]=1
    A[1,2]=-a;A[1,5]=b
    A[3,2]=(9.81+a)/L;A[3,5]=-b/L
    A[5,5]=-1/tau;A[5,6]=1/tau
    D=expm(A*.005);F=D[:6,:6];B=D[:6,6:]
    Q=np.diag([*np.square(v[:5]),1e-5])
    P=solve_discrete_are(F,B,Q,np.eye(1))
    K=-np.linalg.solve(np.eye(1)+B.T@P@B,B.T@P@F)[0]
    assert np.max(np.abs(np.linalg.eigvals(F+B@K[None,:])))<1
    return [*K[[2,3,1,0,4,5]],D[5,6],0,0,0,0]
def transform(c,v):
    if c==12:return lqr(v)
    p,t,kv,kx,ki=v[:5]
    return [p,p*t,p*kv,p*kx,p*ki,0,.20,*v[5:9]]
limits={
11:([2.5,.05,.06,.05,.012,.93,1,.1,.01],[32,.30,.48,.70,.40,.997,80,.91,.28]),
12:([.6,.1,1,.10,.18,.10,4,2,.008],[18,6,40,6,9,.56,21,20,.046])}
limits[13]=limits[11]
def draw(c):
    low,high=map(np.array,limits[c])
    s=np.exp(rng.uniform(np.log(low),np.log(high)))
    if c==11:s[5:]=[1,0,0,0]
    return s
def mutate(c,base,scale):
    v=base*np.exp(rng.normal(0,scale,9))
    v=np.clip(v,*limits[c])
    if c==11:v[5:]=[1,0,0,0]
    elif c==13:v[5]=np.clip(base[5]+rng.normal(0,.015),.93,.997)
    return v
def evaluate(pop,n,stage):
    path=Path('build/tuning.txt')
    batch=[(c,v,transform(c,v)) for c in pop for v in pop[c]]
    path.write_text(''.join(str(c)+' '+' '.join(map(str,g))+'\n' for c,v,g in batch))
    source='build/refine.csv' if stage==4 else 'inputs/dev_deploy.csv'
    raw=subprocess.check_output(['build/tune',source,str(n),'5',path],env=dict(os.environ,OMP_NUM_THREADS='4'))
    r=np.loadtxt(StringIO(raw.decode()),delimiter=',').reshape(len(batch),n,-1)
    out={k:[] for k in pop}
    with open('results/tuning.csv','a') as log:
        for (c,v,g),runs in zip(batch,r):
            # Primary objective: success. Use completion and yaw as small tie breakers.
            passes=int(runs[:,2].sum()); completed=int(runs[:,3].sum())
            yaw=int(((runs[:,10]<=10)&(runs[:,2]>0)).sum())
            score=(passes+.025*completed+.005*yaw)/n
            out[c].append((score,passes,v,g))
            log.write(','.join(map(str,[stage,c,n,passes,completed,yaw,score,*v,*g]))+'\n')
    for k in out:out[k].sort(key=lambda x:-x[0])
    print(stage,n,[(c,out[c][0][1],np.round(out[c][0][-1],3).tolist()) for c in pop],flush=True)
    return out
if "--refine" not in sys.argv:
    Path('results').mkdir(exist_ok=True)
    Path('results/tuning.csv').write_text('stage,method,n,passes,completed,yaw_ok,objective,'+','.join('t'+str(i) for i in range(9))+',p,d,v,x,i,act,alpha,lambda,p0,power,mix\n')
    pop={k:[draw(k) for _ in range(94)] for k in [11,12,13]}
    for c in pop:
        for g in [[12,.16,.27,.24,.076],[20,.14,.29,.25,.073]]:
            pop[c].append(np.array([6.,1,10,1,2,g[0]/60,10,8,.022] if c==12 else g+([.977,15,.6,.12] if c==13 else [1,0,0,0])))
    for i,(n,elite,extra,scale) in enumerate([(56,10,34,.23),(112,7,14,.16),(252,4,0,0),(1344,0,0,0)]):
        res=evaluate(pop,n,i)
        for c in pop:
            good=[a[2] for a in res[c][:elite]]
            pop[c]=good+[mutate(c,good[rng.integers(len(good))],scale) for _ in range(extra)]
# Retest promising candidates on robots 36-67 unused by early elimination.
# Reintroduce all four finalists using their cached full-panel scores.
rng=np.random.default_rng(882713)
rows=list(csv.DictReader(open('results/tuning.csv')))
assert len(rows)==495
lines=Path('inputs/dev_deploy.csv').read_text().splitlines()
Path('build/refine.csv').write_text('\n'.join([lines[0]]+lines[253:477])+'\n')
def theta(r):return np.array([float(r['t'+str(i)]) for i in range(9)])
pop={};prior={}
for c in (11,12,13):
    batch=[r for r in rows if int(r['method'])==c]
    final=sorted([r for r in batch if r['stage']=='3'],key=lambda r:-float(r['objective']))
    prior[c]=[(float(r['objective']),int(r['passes']),theta(r),transform(c,theta(r))) for r in final]
    pop[c]=[theta(r) for r in final]
    for stage in ('2','1','0'):
        pool=sorted([r for r in batch if r['stage']==stage],key=lambda r:-float(r['objective']))
        for r in pool[:6]:
            if not any(np.array_equal(x,theta(r)) for x in pop[c]):pop[c].append(theta(r))
    while len(pop[c])<30:
        pop[c].append(mutate(c,theta(final[int(rng.integers(4))]),.16))
res=evaluate(pop,224,4)
other={c:[r[2] for r in res[c] if not any(np.array_equal(r[2],v[2]) for v in prior[c])][:4] for c in pop}
res=evaluate(other,1344,5)
for c in res:res[c]=sorted(res[c]+prior[c],key=lambda r:-r[0])
with open('src/Tuned.inc','w') as f:
    f.write('// Selected using the development panel only. See tune.py and results/tuning.csv.\n')
    for c,name in [(11,'PID'),(12,'LQR'),(13,'RLS')]:
        f.write('constexpr Gains '+name+'_gains={'+','.join(f'{x:.10e}f' for x in res[c][0][3])+'};\n')
