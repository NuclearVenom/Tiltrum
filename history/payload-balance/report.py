"""Build the self-contained experiment explorer using scored CSV files."""
from analysis import dataset, R
from pathlib import Path
from collections import defaultdict
import csv,gzip,json,math
def summary(panels):
    tables={}
    for panel in panels:
        tables[panel]={}
        for k,t in dataset(panel).items():
            # Aggregate over complete paired cases by scenario and torque group.
            rows=[]
            for r in t:
                rows.append([int(r['id']),int(r['success']),int(r['completed']),int(r['ratio']<=.25),
                         int(r.get('joint',0)),round(r.get('yaw_deg',0),4),round(r['max_x'],4)])
            tables[panel][k]=rows
    return tables
def traces():
    result=defaultdict(list)
    with gzip.open(R/'traction_traces.csv.gz','rt') as f:
        for r in csv.DictReader(f):
            if int(r['id'])%7 not in [3,4,5,6]:continue
            todeg=math.degrees
            result[int(r['id'])].append([round(x,5) for x in (
                todeg(float(r['error_rad'])-float(r['pitch'])),todeg(float(r['tilt_offset'])),
                todeg(float(r['pitch'])),float(r['command']),float(r['weak']),float(r['load'])*1000)])
    return result
def main(panels=('confirm','primary','prior','ablation','planar'),filename='payload-report.html'):
    paired=[]
    for name in ('paired.csv','subsets.csv'):
        with (R/name).open() as f:
            paired.extend(r for r in csv.DictReader(f) if r['criterion']=='success')
    with (R/'observer.csv').open() as f:
        data=[summary(panels),traces(),list(csv.DictReader(f)),paired]
    Path(filename).write_text(Path('report.html.in').read_text().replace('/*DATA*/',json.dumps(data,separators=(',',':'),allow_nan=False)))
if __name__=='__main__':main()
