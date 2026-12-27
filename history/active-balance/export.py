"""Create a C++ profile only after two successful supervised releases."""
import argparse,csv,struct
from pathlib import Path

def header(group,design,mode='lite'):
    root=Path('profiles')/group
    tag=f'{group}_{mode}_qualification.csv'
    with (Path('results')/tag).open() as f:
        row=next((r for r in csv.DictReader(f) if int(r['design'])==design),None)
    if not row or any(row[k]!='1' for k in ('front','back','approved')):
        raise ValueError('This design did not qualify in this mode')
    name=f'{design}.bin'
    blob=(root/mode/'approved'/name).read_bytes()
    if blob!=(root/'active'/name).read_bytes() or len(blob)!=16:
        raise ValueError('Candidate and approved profile must be identical')
    vals=struct.unpack('<4f',blob)
    lo=struct.unpack('<4f',struct.pack('<4f',.052,4,30,-.20))
    hi=struct.unpack('<4f',struct.pack('<4f',1.32,320,240,.20))
    if not all(a<=v<=b for a,v,b in zip(lo,vals,hi)):
        raise ValueError('Invalid profile')
    raw=', '.join(format(v,'.9e')+'f' for v in vals)
    return f'''#pragma once
#include "src/Balance.h"
// Simulation only. {group} robot {design}, qualified for {mode} only.
// Effective pitch length, drive response, yaw gain and motor mismatch.
constexpr tw::Profile robotProfile = {{ {raw} }};
'''
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('group',choices=['new','fast','gazebo'])
    p.add_argument('design',type=int)
    p.add_argument('--mode',choices=['lite','float','fixed','hybrid'],default='lite')
    p.add_argument('--out',type=Path,default=Path('RobotProfile.h'))
    a=p.parse_args()
    a.out.write_text(header(a.group,a.design,a.mode))
    print('Wrote',a.out)
