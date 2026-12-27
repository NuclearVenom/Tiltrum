from assess import read,store,R,audit,pct
from collections import defaultdict
from pathlib import Path
import sys,math
def check(panels):
    summary=[];details=[]
    for g in panels:
        meta=read('inputs/'+g+'_extra.csv')
        obs=audit(R/(g+'_extra.csv'),10)
        cap={int(r['design']):(int(r['centered']),int(r['shifting'])) for r in read(R/(g+'_capacity.csv'))}
        assert len(meta)==len(obs)
        by=defaultdict(list)
        for a,b in zip(meta,obs):
            assert a['id']==b['id']
            i,k=divmod(int(a['id']),32);kind=k//4
            ratio=100*float(a['payload'])/(float(a['mass'])+float(a['wheels']))
            assert cap[i][kind]>0 and abs(ratio-cap[i][kind])<1e-7
            by[i,kind].append(b)
        for i,s in cap.items():
            for k in [0,1]:
                r=by[i,k]
                assert len(r)==(4 if s[k] else 0)
                if not r:continue
                details.append(dict(panel=g,design=i,kind=['centered','shifting'][k],limit=s[k],passes=sum(int(v['success']) for v in r),stops=sum(1-int(v['completed']) for v in r)))
        for kind in ['centered','shifting','both']:
            a=[r for r in details if r['panel']==g and (kind=='both' or r['kind']==kind)]
            n=len(a);passed=sum(t['passes'] for t in a);deaths=sum(t['stops'] for t in a)
            summary.append(dict(panel=g,kind=kind,limits=n,starts=n*4,passes=passed,stops=deaths,pass_pct=pct(passed,4*n),stop_pct=pct(deaths,4*n),limits_failed=sum(t['passes']<4 for t in a),limits_stopped=sum(t['stops']>0 for t in a)))
    store('repeat_designs',details);store('repeat_summary',summary)
if __name__=='__main__':check(sys.argv[1:] or ['test','gztest'])
