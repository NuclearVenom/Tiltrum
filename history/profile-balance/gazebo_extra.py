"""Supplementary same-configuration and retry comparisons. No retuning."""
import gazebo_run as g
from extensions import generate
from pathlib import Path
generate('gazebo')
for phase in ['restart','retry']:
    if phase=='retry':
        g.root=Path('profiles/gazebo_retry')
        g.root.mkdir(exist_ok=True)
        if any(g.root.glob('*.bin')):raise RuntimeError('start with a clean retry folder')
        k,t=g.source('inputs/gazebo_retry_cal.csv')
        g.run('retry_cal',4,k,t,list(range(len(t))),False)
    k,t=g.source(f'inputs/gazebo_{phase}_deploy.csv')
    ids=[i for i,r in enumerate(t) if (g.root/(r['design']+'.bin')).exists()]
    for j,mode in enumerate(['cold','fixed','hybrid','adaptive']):
        if ids or j==0:
            g.run(phase+'_'+mode,j,k,t,ids if j else list(range(len(t))),False)
        else:
            (g.out/f'gazebo_{phase}_{mode}.csv').write_text(g.HEADER+'\n')
