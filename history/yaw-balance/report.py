"""Build an offline interactive report from scored trials and paired traces."""
from analysis import R,load
from pathlib import Path
import csv,gzip,json,math

names=['Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress']
def package(panels):
    out={}
    for key,models in panels.items():
        out[key]={m:[[int(r['id']),int(r['success']),int(r['completed']),round(r['yaw_deg'],7),
                      round(r['asym']*100,5),r.get('bhat',0)*100,
                      round(r['max_x'],5),int(r.get('limited',0)),round(r['seconds'],4),
                      round(r.get('gL',0),3),round(r.get('gR',0),3)]
                     for r in rows] for m,rows in models.items()}
    return out
def traces():
    d={}
    with gzip.open(R/'traces.csv.gz','rt') as f:
        for r in csv.DictReader(f):
            mode=int(float(r['active']))
            a=d.setdefault(str(int(float(r['id']))),[[],[]])[mode-1]
            row=[round(math.degrees(float(r['yaw'])),5)]
            if mode==2:
                row.extend([round(float(r[k]),6) for k in ['left','right','bhat']])
            a.append(row)
    return d
def render(panels,filename):
    template=Path('report.html.in').read_text()
    content=[package(panels),traces(),names]
    Path(filename).write_text(template.replace('/*DATA*/',json.dumps(content,separators=(',',':'),allow_nan=False)))
if __name__=='__main__':render(load(),'balance-report.html')
