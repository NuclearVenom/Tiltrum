"""Generate a small Markdown index to the paired results."""
from pathlib import Path
import csv
def get(p):
 with open('results/'+p+'.csv') as f:return list(csv.DictReader(f))
pairs=get("paired")
def row(kind,name):
 out=[]
 for g in ['test','gztest']:
    s=next(x for x in pairs if x['comparison']==kind and x['scope']==name and x['group']==g)
    out.append(f"{s['a_passes']} → {s['b_passes']} / {s['starts']} ({float(s['a_pass_pct']):.1f}% → {float(s['b_pass_pct']):.1f}%)")
 return ' | '.join(out)
out=['# Results by test','', 'Each cell compares full passes on matched starts. The first two sections compare 0.5.0 with 0.6.0. Only the primary 12-task set enters the headline rate. The two simulation panels contain different designs.','']
for title,kind,items in [
    ('Primary evaluation','primary',['All','Forward','Reverse','Brake','Pivot90','Pivot180','Bend','Circle','Eight','Uphill','Downhill','Bump','Threshold','Empty','Low','High','Offset','Sliding','weak','standard']),
    ('Separate stress commands','stress',['Reversal','Lost command','Push in bend']),
    ('0.6.0 without and with a map cue','preview',['same','varied']),
    ('0.6.0 with extra tilt correction disabled and enabled','ablation',['Sliding'])]:
 out+=['## '+title,'','| Test | Reduced model | Gazebo |','|---|---:|---:|']
 for item in items:out.append('| '+item+' | '+row(kind,item)+' |')
 out.append('')
out+=['See README.md for scoring, failure cases and limitations. Paired uncertainty intervals and additional safety metrics are in results/paired.csv.','']
Path('OUTCOMES.md').write_text('\n'.join(out))
