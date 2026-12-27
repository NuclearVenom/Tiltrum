"""Paired generic profile controls. python3 profile_test.py /path/to/active-balance /path/to/output"""
from pathlib import Path
import sys,struct,subprocess,os,csv,json,hashlib
import numpy as np
root=Path(sys.argv[1]).resolve(); out=Path(sys.argv[2]).resolve()
out.mkdir(exist_ok=True,parents=True)
exe=out/'model'
subprocess.run(['g++','-std=c++17','-fopenmp','-O3',str(root/'fast/main.cpp'),'-o',str(exe)],check=True)
personal=root/'profiles/new/active'
ids=sorted(int(p.stem) for p in personal.glob('*.bin'));assert len(ids)==969
pool=sorted((root/'profiles/fast/active').glob('*.bin'));assert len(pool)==959
median=np.median([struct.unpack('<4f',p.read_bytes()) for p in pool],axis=0)
modes=dict(personal=None,nominal=[0.30,44,62,0],pooled=median)
def scores(path):
 with path.open() as f:return {int(r['id']):int(r['success']) for r in csv.DictReader(f)}
report={'robots':len(ids),'pool_n':len(pool),'seeds':{},'reference_checks':{},'scores':{}}
data={}
for name,seed in modes.items():
 folder=personal if seed is None else out/('profile_'+name)
 if seed is not None:
  folder.mkdir(exist_ok=True);b=struct.pack('<4f',*seed);report['seeds'][name]=struct.unpack('<4f',b)
  for i in ids:(folder/f'{i}.bin').write_bytes(b)
 data[name]={}
 for tag,n in [('restart',1),('deploy',7)]:
  file=out/f'{name}_{tag}.csv'
  subprocess.run([str(exe),str(root/'inputs'/f'new_{tag}.csv'),str(file),'6',str(folder),'-','0','5'],check=True,env=dict(os.environ,OMP_NUM_THREADS='3'))
  a=scores(file);assert set(a)=={i*7+j for i in ids for j in range(n)}
  data[name][tag]=np.array([[a[7*i+j] for j in range(n)] for i in ids])
  if name=='personal':
   ref=root/'results'/f'new_lite_{tag}.csv'
   report['reference_checks'][tag]=dict(bytes=file.read_bytes()==ref.read_bytes(),success=a==scores(ref))
   assert a==scores(ref)
  print(name,tag,sum(a.values()),len(a),flush=True)
def compare(a,b):
 diff=(a-b).mean(1)
 reps=np.random.default_rng(953271).choice(diff,(5000,len(diff))).mean(1)
 return dict(personal_only=int((a>b).sum()),other_only=int((a<b).sum()),personal_minus_other_pp=[round(float(x)*100,4) for x in (diff.mean(),*np.percentile(reps,[2.5,97.5]))])
for name in modes:
 report['scores'][name]={}
 for tag,arr in data[name].items():
  report['scores'][name][tag]=dict(total=int(arr.size),passes=int(arr.sum()),by_case=arr.sum(0).tolist(),all_pass=int(arr.all(1).sum()),**compare(data['personal'][tag],arr))
with (out/'profile-scores.csv').open('w') as f:
 w=csv.writer(f,lineterminator='\n')
 w.writerow(['design','case',*modes])
 for row,i in enumerate(ids):
  for tag,n in [('restart',1),('deploy',7)]:
   for j in range(n):w.writerow([i,'restart' if n==1 else j,*[data[name][tag][row,j] for name in modes]])
(out/'profile-test.json').write_text(json.dumps(report,indent=2)+'\n')
