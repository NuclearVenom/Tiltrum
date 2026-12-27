"""Descriptive analysis after the original trials. Do not use for model selection."""
from assess import read,store,R
all_rows=read(R/'decisions.csv')
reps=read(R/'repeat_designs.csv')
summary=[]
for panel in ('test','gztest'):
    for context in ('ladder','transfer','repeats'):
        for margin in ([0] if context=='repeats' else [0,20]):
            if context=='repeats':
                observations=[(r['design'],4,int(r['passes']),int(r['stops'])) for r in reps if r['panel']==panel]
            else:
                observations=[(r['design'],1,int(r['passed']),int(r['stop'])) for r in all_rows
                    if r['panel']==panel and r['context']==context and int(r['admitted'])
                    and int(r['request_bp'])<=100*(int(r['capacity_pct'])-margin)]
            summary.append(dict(panel=panel,context=context,margin_pp=margin,
                designs=len({i for i,n,p,s in observations}),
                designs_any_failure=len({i for i,n,p,s in observations if p<n}),
                designs_any_stop=len({i for i,n,p,s in observations if s}),
                starts=sum(n for i,n,p,s in observations),
                passed=sum(p for i,n,p,s in observations),
                stops=sum(s for i,n,p,s in observations)))
store('residual',summary)
