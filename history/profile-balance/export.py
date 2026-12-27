"""Turn one recorded 16-byte simulation profile into a C++11 constant."""
from pathlib import Path
import argparse,struct
def read(group,design):
    f=Path('profiles',group,str(design)+'.bin')
    if not f.exists():raise SystemExit(f'No accepted profile for {group} design {design}')
    raw=f.read_bytes()
    if len(raw)!=16:raise ValueError('expected exactly four binary32 values')
    p=struct.unpack('<4f',raw)
    if not all(a<=x<=b for a,x,b in zip([.051999,4,30,-.200001],p,[1.320001,320,240,.200001])):
        raise ValueError('out of range profile')
    return p
def header(group,design):
    vals=read(group,design)
    raw=', '.join(format(v,'.9e')+'f' for v in vals)
    return f'''#pragma once
#include "src/Balance.h"
// Simulated {group} design {design}. For simulation only.
// Effective pitch length, pitch response, yaw response and motor mismatch.
constexpr tw::Profile robotProfile = {{ {raw} }};
'''
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('group',choices=['fast','gazebo','retry']);p.add_argument('design',type=int)
    p.add_argument('--out',type=Path,default=Path('RobotProfile.h'));a=p.parse_args()
    a.out.write_text(header(a.group,a.design))
    print('Wrote',a.out)
