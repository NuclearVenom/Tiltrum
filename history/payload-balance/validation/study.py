"""Supplemental 2D benchmark on independent draws with variable cargo timing."""
from pathlib import Path
import ctypes as ct
import numpy as np
import csv, os, sys, subprocess
here=Path(__file__).resolve().parent
os.chdir(here)
sys.path.insert(0,str(here.parent))
from fresh import designs,PARAMS
subprocess.run('g++ -std=c++17 -O3 -fPIC -shared -fopenmp simulator.cpp -o sim.so'.split(),check=True)
lib=ct.CDLL(str(here/'sim.so'))
lib.batch.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_void_p]
lib.batch.restype=None
d=list(designs(6027839,1536))
x=np.array([r[3:] for r in d],dtype=np.float64)
assert len(PARAMS)==36 and x.shape==(10752,36)
rng=np.random.default_rng(6027840)
x=np.ascontiguousarray(np.column_stack([x,rng.uniform(2.,5.,len(d)),rng.uniform(.30,.90,len(d))]))
out=here.parent/'results'
with (out/'planar_inputs.csv').open('w',newline='') as f:
    wr=csv.writer(f);wr.writerow(['id','design','scenario']+PARAMS+['when','duration'])
    for i,r in enumerate(d):wr.writerow([i,r[1],r[2],*x[i]])
with (out/'planar.csv').open('w',newline='') as f:
    wr=csv.writer(f);wr.writerow(['id','active','completed','success','seconds','max_x','peak_deg','tail_deg','tail_v','tail_x'])
    for mode,code in [(2,22),(4,28)]:
        scores=np.empty((len(x),36),dtype=np.float64)
        lib.batch(x.ctypes.data,len(x),code,scores.ctypes.data)
        assert np.isin(scores[:,:2],[0,1]).all()
        assert np.array_equal(scores[:,1],(scores[:,0]>0)&(scores[:,3]<=.75)&(scores[:,5]<=2)&(scores[:,6]<=.06)&(scores[:,7]<=.10))
        print(mode,len(x),scores[:,:2].sum(axis=0),flush=True)
        for i,r in enumerate(scores):wr.writerow([i,mode,*r[:8]])
