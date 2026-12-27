"""Reanalyse existing outcomes only. Usage: python audit.py /path/to/active-balance"""
import sys, csv, struct, json, math
from pathlib import Path
import numpy as np
from scipy.stats import binomtest
root=Path(sys.argv[1]);out=Path(__file__).resolve().parent
def read(path):
    with (root/path).open() as f:return list(csv.DictReader(f))
def matrix(g,tag):
    return {int(r['id']):int(r['success']) for r in read('results/'+g+'_'+tag+'.csv')}
def pct(x):return round(float(x)*100,4)
def interval(a):
    a=np.array(a);rng=np.random.default_rng(953271)
    b=rng.choice(a,size=(5000,len(a))).mean(axis=1)
    return [pct(x) for x in [a.mean(),*np.percentile(b,[2.5,97.5])]]
def mh(a,b):
    x,y=np.sum(a&~b),np.sum(b&~a)
    return [int(x),int(y),round(float(binomtest(x,x+y).pvalue),6) if x+y else 1]
def ident(P,I):
    a=np.array([I[i] for i in P]);b=np.array(list(P.values()))
    return dict(n=len(a),direction=int(sum(a*b>0)),zero=int(sum(b==0)),error_pp=pct(np.mean(abs(b-a))),median_error_pp=pct(np.median(abs(b-a))),zero_baseline_pp=pct(np.mean(abs(a))),corr=round(float(np.corrcoef(a,b)[0,1]),4) if len(a)>1 and a.std()>0 and b.std()>0 else None)
def study(g):
    I={int(x['design']):float(x['asym']) for x in read('inputs/'+g+'_cal.csv')}
    U={}
    for method in ['passive','settle','active']:
        U[method]={int(f.stem):struct.unpack('<4f',f.read_bytes())[-1] for f in sorted((root/'profiles'/g/method).glob('*.bin'))}
    P=U['active'];J=sorted(P.keys()&U['settle'].keys())
    l={i:P[i] for i in J};s={i:U['settle'][i] for i in J}
    a=np.array([i in P for i in I]);b=np.array([i in U['settle'] for i in I]);c=np.array([i in U['passive'] for i in I])
    q=read(f'results/{g}_lite_qualification.csv')
    assert set(P)=={int(r['design']) for r in q}
    sim=matrix(g,'lite_deploy');restart=matrix(g,'lite_restart')
    model={m:matrix(g,m+'_deploy') for m in (['lite','float'] if g=='gazebo' else ['lite','float','hybrid','fixed'])}
    summary={}
    for k in ['all','front','back','approved','rejected']:
        A=sorted(int(r['design']) for r in q if k=='all' or (k=='rejected' and r['approved']=='0') or r.get(k)=='1')
        scores=[sum(sim[7*i+j] for j in range(7)) for i in A]
        summaries={m:sum(mo[7*i+j] for i in A for j in range(7)) for m,mo in model.items()}
        summary[k]=dict(n=len(A),restart=sum(restart[7*i] for i in A),deploy=sum(scores),allseven=scores.count(7),total=len(A)*7,
            results_fixed_group=summaries,mismatch=ident({i:P[i] for i in A},I))
    names=['lite','float'] if g=='gazebo' else ['lite','float','hybrid','fixed']
    change={}
    for i,x in enumerate(names):
        for y in names[i+1:]:
            change[x+' minus '+y]=interval([sum(model[x][7*k+j]-model[y][7*k+j] for j in range(7))/7 for k in sorted(P)])
    return dict(n=len(I),coverage=[len(U[k]) for k in ['passive','settle','active']],settle_vs_passive=mh(b,c),active_vs_settle=mh(a,b),mismatch_settle_common=ident(s,I),mismatch_active_common=ident(l,I),
        paired_change_abs_error_pp=interval([abs(l[i]-I[i])-abs(s[i]-I[i]) for i in J]),gates=summary,paired_deployment_delta_pp=change)
d={g:study(g) for g in ('new','fast','gazebo')}
def dump(x):return json.dumps(x,indent=2,allow_nan=False)+'\n'
(out/'reanalysis.json').write_text(dump(d))
for g,t in d.items():
 print(g,t['settle_vs_passive'],t['active_vs_settle'],t['paired_change_abs_error_pp'],t['mismatch_settle_common'],t['mismatch_active_common'])
 print([(k,v['n'],v['restart'],v['deploy'],v['allseven']) for k,v in t['gates'].items()])
 print(t['gates']['approved']['mismatch'],t['gates']['all']['results_fixed_group'],t['paired_deployment_delta_pp'])
print('959/959 exact iid two-sided 95%',binomtest(959,959).proportion_ci())
labels=['Empty','Low load','High load','Off-center','Sliding','Push','Combined']
with (out/'common-cohort.csv').open('w') as f:
 w=csv.writer(f,lineterminator='\n')
 w.writerow(['panel','condition','fitted_robots','fixed_pass','hybrid_pass','lite_pass','adaptive_pass','hybrid_minus_fixed','lite_minus_hybrid'])
 for group in ('new','fast','gazebo'):
    methods=['fixed','hybrid','lite','float'] if group!='gazebo' else ['lite','float']
    M={m:matrix(group,m+'_deploy') for m in methods}
    assert all(M[m].keys()==M['lite'].keys() for m in M)
    for j,label in enumerate(labels):
        vals={m:sum(v for k,v in A.items() if k%7==j) for m,A in M.items()}
        w.writerow([group,label,len(M['lite'])//7,*[vals.get(k,'') for k in ('fixed','hybrid','lite','float')],*([vals['hybrid']-vals['fixed'],vals['lite']-vals['hybrid']] if group!='gazebo' else ['',''])])
