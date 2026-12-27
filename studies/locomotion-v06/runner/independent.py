from pathlib import Path
from zipfile import ZipFile
import csv,io
def keys(f):
 return set(tuple(r[k] for k in ['mass','height','gyration','radius','wheels']) for r in csv.DictReader(f))
previous=set()
for archive in ['locomotion/locomotion-study','payload-capacity/payload-capacity-study','loaded-stability/loaded-stability-study']:
 with ZipFile('/workspace/'+archive+'.zip') as z:
    for name in z.namelist():
        if name.endswith('_cal.csv'):
            these=keys(io.TextIOWrapper(z.open(name)))
            print(name,len(these))
            previous.update(these)
for g in ['test','gztest']:
 with open('inputs/'+g+'_cal.csv') as f: k=keys(f)
 print(g,len(k),'designs, previously matched',len(k&previous))
 assert not k&previous
 previous.update(k)
