"""Reproduce the frozen headless benchmark. Run 'python bench.py --help'."""
from pathlib import Path
import os, ctypes as ct, subprocess, json, argparse, time
os.environ["OPENBLAS_NUM_THREADS"]="1"
import numpy as np
import pandas as pd
import scipy.linalg as la
from scipy.optimize import differential_evolution

ROOT=Path(__file__).resolve().parent
os.chdir(ROOT)
RES=Path("results")
RES.mkdir(exist_ok=True)
SRC=Path("simulator.cpp")
if not Path("sim.so").exists() or max(SRC.stat().st_mtime,Path("guarded_balance.hpp").stat().st_mtime)>Path("sim.so").stat().st_mtime:
    subprocess.run("g++ -std=c++17 -O3 -fPIC -shared -fopenmp simulator.cpp -o sim.so".split(),check=True)
lib=ct.CDLL(str(ROOT/'sim.so'))
ptr=ct.c_void_p
lib.batch.argtypes=[ptr,ct.c_int,ptr,ct.c_int,ct.c_int,ct.c_int,ct.c_int,ptr,ptr]
lib.batch.restype=None
D=np.pi/180
PARAMS="mass height gyration radius wheels torque free_speed lag payload ph pd shift impulse grip delay tilt gbias abias counts seed".split()
METRICS="completed success seconds max_x peak_deg tail_deg tail_v tail_x rms_cmd sat_s slip_s loss settling_s variation_s".split()
TRACE="t x v body_deg error_deg estimate_deg cmd motor_Nm trim_deg scale slip_speed odom".split()
METHODS=['Tilt PD','Nominal LQR','Fixed feedback','Integral trim','Offset observer','Observer + RLS','Guarded integral']
# Empty chassis m, h, pitch radius of gyration about COM, wheel radius, wheel mass total,
# combined current limited torque, no-load speed, torque lag, encoder counts per wheel rev.
ROBOTS={
    'Mini':      (.45,.080,.047,.032,.110,.155,1.95,.009,720),
    'Low box':   (3.8,.112,.111,.057,.69,2.15,2.30,.013,1024),
    'Mid-size':  (2.2,.230,.132,.065,.54,1.62,2.65,.012,1200),
    'Tall mast': (3.1,.505,.320,.082,.76,2.90,3.10,.015,1600),
    'Carrier':   (13.,.345,.215,.110,2.9,15.5,3.65,.018,2048),
    'Low torque':(4.5,.235,.132,.068,.92,1.28,2.05,.020,1200),
}
SCENARIOS=['Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress']

def simulate(par,kind,k,duration=10,sub=5,trace=False):
    p=np.ascontiguousarray(np.atleast_2d(par),dtype=float)
    k=np.ascontiguousarray(np.atleast_2d(k),dtype=float)
    assert p.shape[1]==len(PARAMS) and k.shape[1]==7 and 0<=kind<=8
    assert np.all((p[:,14]>=0)&(p[:,14]<16)) and duration>=1 and sub>=1
    n=int(round(duration*200))
    res=np.empty((len(k),len(p),len(METRICS)))
    path=np.full((n,len(TRACE)),np.nan) if trace else None
    if trace: assert len(k)==len(p)==1
    lib.batch(p.ctypes.data,len(p),k.ctypes.data,len(k),kind,n,sub,res.ctypes.data,
              path.ctypes.data if trace else None)
    if trace: return pd.DataFrame(path,columns=TRACE).dropna()
    return res

def case(robot,scene,rng,level=1):
    m,h,j,r,mw,tq,free,lag,counts=robot
    u=rng.uniform
    sign=lambda: rng.choice([-1,1])
    load=shift=offset=kick=0.
    if scene not in (0,5): load=m*u(.40,.80)
    pheight=h*(.55 if scene==1 else 1.85 if scene==2 else 1.18)
    if scene in (3,4,6):
        offset=sign()*h*u(.14,.30)
        shift=int(scene in (4,6))
    if scene in (5,6): kick=sign()*(m+mw+load)*u(.14,.42)
    grip=u(.55,.95); delay=rng.integers(0,3)
    if scene==6:
        grip=u(.32,.55); tq*=.68; free*=.83; lag*=1.25; delay=rng.integers(2,5)
    return [m*u(.93,1.07),h*u(.90,1.10),j*u(.9,1.1),r,mw,tq*u(.88,1.12),
            free,lag*u(.82,1.18),load,pheight,offset,shift,kick,grip,delay,
            sign()*D*u(1,7)*level, D*u(-.16,.16), D*u(-.23,.23),counts,
            rng.integers(1,2**32-1)]

def testset(reps=64):
    rng=np.random.default_rng(398716)
    rows=[]
    for name,robot in ROBOTS.items():
        for sc,scene in enumerate(SCENARIOS):
            for rep in range(reps):
                rows.append([len(rows),name,scene,rep,*case(robot,sc,rng)])
    return pd.DataFrame(rows,columns=['id','robot','scenario','rep',*PARAMS])

def trainset(n=96):
    # Distinct virtual designs, not selected cases from the evaluation set.
    rng=np.random.default_rng(9312); u=rng.uniform
    rows=[]
    for i in range(n):
        h=np.exp(u(np.log(.077),np.log(.55)))
        m=np.exp(u(np.log(.38),np.log(15)))
        r=np.clip(u(.17,.50)*h,.032,.12)
        body=(m,h,h*u(.38,.97),r,m*u(.16,.30),m*9.81*r*u(.50,1.26),
              u(1.85,3.9),u(.008,.019),rng.choice([720,1024,1440,2048]))
        rows.append(case(body,[0,1,2,3,4,5,6,3][i%8],rng))
    return np.array(rows)

def lqr():
    # Linearization about the upright, unloaded nominal design. Command is normalized torque.
    m,h,k,r,mw,tq=2.5,.25,.15,.064,.52,1.60
    M=m+1.6*mw; b=m*h; J=m*(h*h+k*k)
    mat=np.array([[M,b],[b,J]])
    acc=la.solve(mat,np.array([[0,-.22*(m+mw),0,0,tq/r],[0,0,9.81*b,0,-tq]]))
    A=np.zeros((5,5)); A[0,1]=A[2,3]=1; A[[1,3]]=acc
    disc=la.expm(A*.005); F=disc[:4,:4]; B=disc[:4,4:]
    Q=np.diag(1./np.array([.35,.70,.12,1.6])**2)
    R=np.array([[1/.55**2]])
    P=la.solve_discrete_are(F,B,Q,R)
    K=-la.solve(R+B.T@P@B,B.T@P@F).ravel()
    return np.r_[K[[2,3,1,0]],0.,0.,0.]

def tune():
    p=trainset()
    pd.DataFrame(p,columns=PARAMS).to_csv(RES/'training.csv',index=False)
    gains={}
    start=time.monotonic()
    def search(kind,bounds,x0,iters):
        # Jointly search log gains for fixed and integral controllers.
        def obj(x):
            pts=np.atleast_2d(x.T)
            k=np.zeros((len(pts),7)); k[:,:len(bounds)]=np.exp(pts)
            vals=simulate(p,kind,k,8,3)[:,:,METRICS.index('loss')]
            return vals.mean(1)+.18*np.sort(vals,axis=1)[:,-20:].mean(1)
        result=differential_evolution(obj,np.log(bounds),seed=145+kind,popsize=5,
                 maxiter=iters,tol=.001,updating="deferred",polish=False,
                 vectorized=True,x0=np.log(x0))
        k=np.zeros(7); k[:len(bounds)]=np.exp(result.x)
        print(f"{time.monotonic()-start:.1f}s, {METHODS[kind]}, cost {result.fun:.4f}",k,flush=True)
        return k
    bounds=[(1.4,22),(.09,2.1),(.18,6.5),(.12,7.5)]
    base=lqr()
    gains[METHODS[0]]=search(0,bounds[:2],[5,.55],10)
    gains[METHODS[1]]=base
    fixed=search(2,bounds,[6,.64,1.6,1.5],24)
    gains[METHODS[2]]=fixed
    gains[METHODS[3]]=search(3,bounds+[(.08,8)],np.r_[fixed[:4],.72],28)
    obs=search(4,bounds+[(.18,3),(.10,.85)],np.r_[fixed[:4],.95,.34],28)
    gains[METHODS[4]]=obs
    # Ablation: same feedback and observer, only the online gain multiplier changes.
    options=np.tile(obs,(10,1)); options[:,6]=np.linspace(.10,1,10)
    cost=simulate(p,5,options,8,3)[:,:,METRICS.index('loss')]
    best=(cost.mean(1)+.18*np.sort(cost,axis=1)[:,-20:].mean(1)).argmin()
    gains[METHODS[5]]=options[best]
    gains[METHODS[6]]=gains[METHODS[3]].copy()
    print('RLS scale search',cost.mean(1),flush=True)
    Path('gains.json').write_text(json.dumps({name:list(k) for name,k in gains.items()},indent=2)+'\n')
    return gains

def evaluate(frame,gains,sub=5):
    results=[]
    for kind,name in enumerate(METHODS):
        a=simulate(frame[PARAMS].values,kind,gains[name],sub=sub)[0]
        stats=pd.DataFrame(a,columns=METRICS)
        stats.insert(0,'controller',name)
        results.append(pd.concat([frame[['id','robot','scenario','rep']].reset_index(drop=True),stats],axis=1))
    return pd.concat(results,ignore_index=True)

def benchmark(gains):
    frame=testset(); frame.to_csv(RES/'test_cases.csv',index=False)
    df=evaluate(frame,gains)
    df.to_csv(RES/'outcomes.csv',index=False,float_format="%.9g")
    summary=df.groupby('controller',sort=False).agg(runs=('id','size'),track_completed=('completed','sum'),
              successes=('success','sum'),median_excursion=('max_x','median'),median_cmd=('rms_cmd','median'))
    print(summary.to_string())
    summary.to_csv(RES/'summary.csv')
    for group in ['robot','scenario']:
        tab=df.pivot_table(index=group,columns='controller',values='success')[METHODS]
        tab.to_csv(RES/f'by_{group}.csv')
        print((100*tab).round(1).to_string())
    sample=frame[frame.rep<8].copy()
    fine=evaluate(sample,gains,10)
    coarse=df[df.rep<8].reset_index(drop=True)
    assert all(coarse.id==fine.id) and all(coarse.controller==fine.controller)
    both=(fine.completed==1)&(coarse.completed==1)
    v=fine[['id','controller']].copy()
    v['change']=abs(fine.success-coarse.success)
    v['peak_delta_deg']=abs(fine.peak_deg-coarse.peak_deg)[both]
    v['range_delta_m']=abs(fine.max_x-coarse.max_x)[both]
    v.to_csv(RES/'convergence.csv',index=False)
    print(v.groupby('controller').agg(changes=('change','sum'),n=('id','size'),p50_deg=('peak_delta_deg','median'),p50_m=('range_delta_m','median')))
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument('--tune',action='store_true',help='Refit on training designs first')
    ap.add_argument('--train-only',action='store_true',help='Fit and stop')
    args=ap.parse_args()
    gs=tune() if args.tune or args.train_only else json.loads(Path('gains.json').read_text())
    if not args.train_only: benchmark(gs)
