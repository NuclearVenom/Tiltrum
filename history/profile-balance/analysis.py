"""Audit the pairing and denominators, then derive design-level outcome tables."""
from pathlib import Path
import csv,struct,math,collections,statistics,sys
import numpy as np
R=Path('results')
P=Path('profiles')
modes=['cold','fixed','hybrid','adaptive']
states=['accepted','incomplete','unsafe','unsettled','too little excitation','drift']
def load(f):
    with open(f) as file:return list(csv.DictReader(file))
def write(name,rows):
    assert rows
    with (R/(name+'.csv')).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader();w.writerows(rows)
def panel(inputs):
    return {int(t['id']):t for t in load(Path('inputs')/(inputs+'.csv'))}
def scored(path):
    table={m:{} for m in range(5)}
    for row in load(R/(path+'.csv')):
        r={k:float(v) for k,v in row.items()}
        i=int(r['id']); k=int(r['active'])
        assert i not in table[k]
        finished=r['peak_deg']<=35 and r.get('roll_deg',0)<=35 and r['max_x']<=3
        passed=finished and r['max_x']<=.75 and r['tail_deg']<=2 and r['tail_x']<=.10 and r['tail_v']<=.06
        assert r['success']==passed and r['completed']==finished and 0<r['seconds']<=10
        if finished:assert r['seconds']==10
        if 'frames' in r:
            assert r['frames']==round(r['seconds']*200) and r['max_drive']<=1 and r['common_error']<1.e-6
        if 'missed' in r:assert r['missed']==(int(round(r['seconds']*200))//20 if '_late' in path else 0)
        table[k][i]=r
    return table
def calibration(group):
    inp=panel(group+'_cal');d=scored(group+'_cal')[4]
    assert set(inp)==set(d)
    eligible=set()
    for i,row in inp.items():
        num=i//7
        base=P/group/str(num)
        f=base.with_suffix('.diag')
        status='early stop'
        log=['']*12
        if f.exists():
            log=f.read_text().strip().split(',')
            assert len(log)==12 and int(log[1])==2000
            status=states[int(log[0])]
        else:assert not d[i]['completed']
        assert base.with_suffix('.bin').is_file()==(status=='accepted')
        if status=='accepted':
            eligible.add(num)
            raw=base.with_suffix('.bin').read_bytes()
            assert len(raw)==16 and struct.pack('<4f',*map(float,log[4:8]))==raw
            assert int(log[2])>=2 and all(float(x)<=cut+1e-6 for x,cut in zip(log[8:],[.05,.12,.10,.12]))
        attempts.append(dict(group=group,design=num,status=status,cal_pass=int(d[i]['success']),seconds=d[i]['seconds'],
             pitch_updates=log[2],yaw_updates=log[3],length=log[4],response=log[5],yaw_gain=log[6],mismatch=log[7],
             rms_pitch=log[8],rms_rate=log[9],rms_speed=log[10],rms_odom=log[11]))
    print(group,len(d),'designs, accepted',len(eligible),collections.Counter(r['status'] for r in attempts if r['group']==group))
    return eligible
def get(group,tag=''):
    if group=='fast':
        name={'':'fast_deploy','retry':'retry_deploy','restart':'restart_deploy','late':'fast_deploy_late','fine':'fast_deploy_fine'}[tag]
        return scored(name)
    return {k:scored('_'.join(filter(bool,[group,tag,mode])))[k] for k,mode in enumerate(modes)}
def compare(label,typ,mode,base,updated):
    assert set(base)==set(updated)
    if not base:return
    ids=sorted(base)
    ds=sorted(set(i//7 for i in ids))
    values=collections.defaultdict(int);gained=lost=0
    for i in ids:
        change=int(updated[i]['success']-base[i]['success'])
        values[i//7]+=change
        gained+=change>0;lost+=change<0
    vec=np.array(list(values.values()))
    assert len(ids)%len(ds)==0
    rng=np.random.default_rng(932501)
    # Paired resampling keeps each design's seven outcomes together.
    boot=np.concatenate([rng.choice(vec,(500,len(vec))).sum(axis=1) for j in range(8)])*(100/len(ids))
    low,high=np.percentile(boot,[2.5,97.5])
    pairs.append(dict(group=label,baseline=typ,mode=mode,designs=len(ds),trials=len(ids),gained=gained,lost=lost,
        net_pp=round(100*(gained-lost)/len(ids),4),lo95_pp=round(low,4),hi95_pp=round(high,4)))
def summarize(label,inp,d,eligible):
    ids=set(inp)
    paired={i for i in ids if i//7 in eligible}
    assert set(d[0])==ids and all(set(d[k])==paired for k in [1,2,3])
    assert len(paired) in (len(eligible),7*len(eligible))
    subset={i:d[0][i] for i in paired}
    for mode,t in [('cold_all',d[0]),('cold_paired',subset)]+[(modes[k],d[k]) for k in [1,2,3]]:
        scs=list(dict.fromkeys(r['scenario'] for r in inp.values()))
        if not t:continue
        for sc in ['All']+scs:
            ix=[i for i in inp if sc=='All' or inp[i]['scenario']==sc]
            active=[i for i in ix if i in t]
            bydesign=collections.defaultdict(list)
            for i in active:bydesign[i//7].append(int(t[i]['success']))
            passes=sum(int(t[i]['success']) for i in active)
            n=len(active)
            # cold_paired is just the matched comparison and carries no export failure penalty.
            denominator=n if mode=='cold_paired' else len(ix)
            stats.append(dict(group=label,mode=mode,scenario=sc,designs_ran=len(bydesign),designs_total=len(set(i//7 for i in ix)),
                qualified_trials=n,passes=passes,conditional_pct=round(100*passes/n,4),opportunities=denominator,
                end_to_end_pct=round(100*passes/denominator,4) if mode!='cold_paired' else '',
                stops=sum(not t[i]['completed'] for i in active),
                pass_and_yaw=sum(int(t[i]['success'] and t[i]['yaw_deg']<=10) for i in active),
                all_pass_designs=sum(all(x) for x in bydesign.values())))
        if mode in modes[1:]:
            compare(label,'cold_paired',mode,subset,t)
            if mode!='adaptive':compare(label,'adaptive',mode,d[3],t)
            for i in sorted(t):
                if t[i]['success']!=subset[i]['success']:
                    changes.append(dict(group=label,id=i,design=i//7,scenario=inp[i]['scenario'],mode=mode,
                        cold=int(subset[i]['success']),loaded=int(t[i]['success']),cold_peak=subset[i]['peak_deg'],
                        loaded_peak=t[i]['peak_deg'],loaded_seconds=t[i]['seconds']))
def study(group,extras=True):
    accepted=calibration(group)
    cal=panel(group+'_cal');inp=panel(group+'_deploy');d=get(group)
    assert len(cal)==(1024 if group=='fast' else 48) and len(inp)==7*len(cal)
    assert len({r['radius'] for r in cal.values()})==len(cal)
    for i,r in inp.items():
        s=cal[(i//7)*7]
        assert all(s[q]==r[q] for q in 'mass height gyration radius wheels counts lash coulomb viscous dead sag encoder_side scale_error extra_noise asym'.split())
        if i%7!=6:assert all(s[q]==r[q] for q in 'torque free_speed lag delay'.split())
        assert float(r['voltage'])<float(s['voltage']) and r['grip']!=s['grip']
        inertia=lambda x:float(x['rotor'])*sum(float(x[k]) for k in ['mass','wheels','payload'])
        assert math.isclose(inertia(s),inertia(r))
    summarize(group,inp,d,accepted)
    prefix='' if group=='fast' else group+'_'
    retry=prefix+'retry'
    boot=get(group,'restart')
    restart=panel(prefix+'restart_deploy')
    for i,p in restart.items():
        assert all(p[k]==cal[i][k] for k in p if k not in ('scenario','tilt','seed','gap_init'))
    summarize(group+'_restart',restart,boot,accepted)
    other=calibration(retry)
    assert not accepted&other
    sub=panel(retry+'_deploy')
    assert sub=={i:p for i,p in inp.items() if i//7 not in accepted}
    rd=get(group,'retry')
    summarize(group+'_retry',sub,rd,other)
    merged={0:d[0],**{k:{**d[k],**rd[k]} for k in [1,2,3]}}
    summarize(group+'_two_attempts',inp,merged,accepted|other)
    if group=='fast' and extras:
        for test in ['late','fine']:
            alt=get(group,test)
            selection=set(alt[0])
            assert selection==set(range(len(inp) if test=='late' else 64*7))
            summarize(group+'_'+test,{i:inp[i] for i in selection},alt,accepted & {i//7 for i in selection})
            for k in range(4):
                compare(group+'_'+test,'normal '+modes[k],modes[k],{i:d[k][i] for i in alt[k]},alt[k])
    print(group,'valid paired records, scores, fixed chassis and profile bytes')
if __name__=='__main__':
    attempts=[];stats=[];pairs=[];changes=[]
    study('fast','--partial' not in sys.argv)
    if '--partial' not in sys.argv and '--fast' not in sys.argv:
        study('gazebo')
        assert {r['radius'] for r in panel('fast_cal').values()}.isdisjoint({r['radius'] for r in panel('gazebo_cal').values()})
    for name,data in [('calibrations',attempts),('summary',stats),('comparisons',pairs),('switches',changes)]:write(name,data)
    print('Validated profiles, denominators and paired sets.')
