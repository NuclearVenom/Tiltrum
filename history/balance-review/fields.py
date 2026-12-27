"""Run AFTER profile_test.py. Same two arguments. File-level ablation with nominal replacements."""
from pathlib import Path
import sys,struct,subprocess,os,csv,json
import numpy as np
root=Path(sys.argv[1]).resolve(); out=Path(sys.argv[2]).resolve()
exe=out/'model'
personal=root/'profiles/new/active'
profiles={int(p.stem):list(struct.unpack('<4f',p.read_bytes())) for p in personal.glob('*.bin')}
ids=sorted(profiles);assert len(ids)==969
nom=[.3,44,62,0]
cases=dict(no_length=[0],no_response=[1],no_yaw_gain=[2],no_mismatch=[3],pitch_only=[2,3],length_only=[1,2,3],height_only=[1,2,3])
with (root/"inputs/new_cal.csv").open() as f:
 heights={int(r["design"]):float(r["height"]) for r in csv.DictReader(f)}
folder=out/'field_input'
folder.mkdir(exist_ok=True)
for name,idx in cases.items():
 if len(sys.argv)>3 and name not in sys.argv[3:]:continue
 for i,r in profiles.items():
  if name=="height_only":r=[heights[i],*r[1:]]
  (folder/f'{i}.bin').write_bytes(struct.pack('<4f',*[nom[k] if k in idx else v for k,v in enumerate(r)]))
 for tag,n in [('restart',1),('deploy',7)]:
  file=out/f'{name}_{tag}.csv'
  subprocess.run([str(exe),str(root/'inputs'/f'new_{tag}.csv'),str(file),'6',str(folder),'-','0','5'],check=True,env=dict(os.environ,OMP_NUM_THREADS='3'))
def read(name,tag):
 with (out/f'{name}_{tag}.csv').open() as f:
  a={int(r['id']):[int(r['success']),float(r['yaw_deg'])] for r in csv.DictReader(f)}
 n=7 if tag=='deploy' else 1
 assert set(a)=={i*7+j for i in ids for j in range(n)}
 v=np.array([[a[i*7+j] for j in range(n)] for i in ids])
 return v[:,:,0],v[:,:,0]*(v[:,:,1]<=10),v[:,:,1]
def delta(a,b):
 diff=(a-b).mean(1)
 reps=np.random.default_rng(953271).choice(diff,(5000,len(diff))).mean(1)
 return [round(float(x)*100,4) for x in (diff.mean(),*np.percentile(reps,[2.5,97.5]))]
report={}
with (out/'fields.csv').open('w') as f:
 w=csv.writer(f,lineterminator='\n')
 w.writerow(['mode','restart','deploy','deploy_and_peak_yaw_within_10','balance_pp_personal_minus_mode','lower','upper','joint_pp_personal_minus_mode','lower_joint','upper_joint','restart_pp_personal_minus_mode','lower_restart','upper_restart'])
 p,j,y=read('personal','deploy')
 r=read('personal','restart')[0]
 for k in ['personal','nominal','pooled',*cases]:
  a,b,ya=read(k,'deploy');c=read(k,'restart')[0]
  w.writerow([k,int(c.sum()),int(a.sum()),int(b.sum()),*delta(p,a),*delta(j,b),*delta(r,c)])
