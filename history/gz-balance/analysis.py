"""Recheck each individual score, join to old simulation and summarize by design."""
import csv,math,random,statistics,collections
from pathlib import Path
def read(name):
    with open(name,newline='') as f:return list(csv.DictReader(f))
def write(name,rows):
    with open('results/'+name+'.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
def cast(row):
    d={k:float(v or 'nan') for k,v in row.items() if k!='method'}
    for k in ['id','active','completed','success','frames']:
        if k in d:d[k]=int(d[k])
    return d
def panel(name,active=1):
    rows=read('results/'+name+'.csv')
    d={int(r['id']):cast(r) for r in rows if int(r['active'])==active}
    assert len(d)==sum(int(r['active'])==active for r in rows)
    for i,r in d.items():
        assert r['frames']==round(r['seconds']*200) and 0<r['frames']<=2000
        assert all(math.isfinite(v) for k,v in r.items() if not k.startswith('tail'))
        finished=(r['seconds']==10 and r['peak_deg']<=35 and r['roll_deg']<=35 and r['max_x']<=3)
        assert finished==bool(r['completed'])
        assert finished or r['peak_deg']>35 or r['roll_deg']>35 or r['max_x']>3
        assert r['success']==int(finished and r['max_x']<=.75 and r['tail_x']<=.1 and r['tail_v']<=.06 and r['tail_deg']<=2)
        assert (r['first_alarm']<0)==(r['alarm_s']==0)
        assert r['alarm_s']<=r['seconds']+.00001
        assert r['lead_s']<=r['alarm_s']+.00001
        assert r['voltage_s']<=r['seconds']+.00001
    return d
cases=read('cases.csv')
scenarios=[r['scenario'] for r in cases[:7]]
def old(method):
    return {int(r['id']):cast(r) for r in read('planar.csv') if r['method']==method}
def stats(name,d):
    n=len(d)
    designs=collections.defaultdict(list)
    for i,r in d.items():designs[i//7].append(r['success'])
    wins=sum(r['success'] for r in d.values())
    done=sum(r['completed'] for r in d.values())
    falls=[r for r in d.values() if r['peak_deg']>35 or r.get('roll_deg',0)>35]
    warned=[r for r in falls if r['first_alarm']>=0]
    alarms=[r for r in d.values() if r['first_alarm']>=0]
    lead=[r.get('lead_s',r.get('alarm_lead')) for r in warned]
    return dict(panel=name,n=n,designs=len(designs),all_seven=sum(sum(z)==7 for z in designs.values()) if n==len(designs)*7 else '',
        passes=wins,pass_pct=round(100*wins/n,4),completed=done,falls=len(falls),other_stops=n-done-len(falls),unsettled=done-wins,
        warned_falls=len(warned),other_warnings=len(alarms)-len(warned),
        final_warning_at_least_100ms=sum(x>=.1 for x in lead),median_lead_ms=round(1000*statistics.median(lead),2) if lead else '',
        median_yaw_deg=round(statistics.median(r.get('yaw_deg',0) for r in d.values()),3) if 'yaw_deg' in next(iter(d.values())) else '',
        peak_yaw_deg=round(max(r.get('yaw_deg',0) for r in d.values()),3) if 'yaw_deg' in next(iter(d.values())) else '',
        peak_gap_factor=round(max(r.get('gap_fraction',0) for r in d.values()),4) if 'gap_fraction' in next(iter(d.values())) else '')
def compare(name,a,b):
    keys=sorted(set(a)&set(b))
    u=[a[i]['success'] for i in keys];v=[b[i]['success'] for i in keys]
    assert len(keys)==min(len(a),len(b))
    changes=collections.defaultdict(list)
    for i,x,y in zip(keys,u,v):changes[i//7].append(y-x)
    assert len(set(map(len,changes.values())))==1
    # Bootstrap entire robot designs. A discrete distribution avoids a large resampling matrix.
    from collections import Counter
    counts=Counter(sum(z) for z in changes.values())
    n=len(changes);rng=random.Random(103811)
    values=list(counts.keys())
    boot=sorted(sum(rng.choices(values,weights=list(counts.values()),k=n))*100/len(keys) for _ in range(4000))
    return dict(comparison=name,n=len(keys),before=sum(u),after=sum(v),new_pass=sum(x<y for x,y in zip(u,v)),new_failure=sum(x>y for x,y in zip(u,v)),
            pct_point_change=round((sum(v)-sum(u))*100/len(keys),4),paired_low=round(boot[100],4),paired_high=round(boot[3899],4))
def main():
    a=old('Recovery')
    wide=panel('population');fine=panel('main')
    assert list(wide)==list(range(10752)) and list(fine)==list(range(700))
    panels={'Previous planar':a,'Gazebo 2.5 ms':wide,'Gazebo 1 ms':fine}
    paired=[compare('planar to Gazebo 2.5 ms',a,wide),compare('planar to Gazebo 1 ms',a,fine),compare('2.5 ms to 1 ms',wide,fine)]
    details=[]
    for sc in scenarios:
        ids=[i for i in wide if cases[i]['scenario']==sc]
        details.append(dict(scenario=sc,n=len(ids),planar=sum(a[i]['success'] for i in ids),gazebo=sum(wide[i]['success'] for i in ids),
           gazebo_pct=round(100*sum(wide[i]['success'] for i in ids)/len(ids),3),
           falls=sum(wide[i]['peak_deg']>35 for i in ids),fine_n=sum(i in fine for i in ids),fine_passes=sum(fine[i]['success'] for i in ids if i in fine)))
    if Path('results/monitor.csv').exists():
        m=panel('monitor',0)
        assert set(m)==set(fine)
        panels['Recovery 2.5 ms subset']={i:wide[i] for i in m}
        panels['Previous predictor 2.5 ms']=m
        paired.append(compare('monitor to recovery at 2.5 ms',m,wide))
    if Path('results/asymmetric.csv').exists():
        m=panel('asymmetric')
        assert set(m)=={i for i in fine if i%7 in (0,5,6)}
        equal={i:fine[i] for i in m}
        panels['Equal motors 1 ms subset']=equal
        panels['Unequal motors 1 ms']=m
        mismatch=[]
        for k in [0,5,6]:
            for label,data in [('Equal',equal),('Unequal',m)]:
                part=[r for i,r in data.items() if i%7==k]
                mismatch.append(dict(scenario=scenarios[k],motors=label,n=len(part),passes=sum(r['success'] for r in part),
                    stops=sum(1-r['completed'] for r in part),median_peak_yaw=round(statistics.median(r['yaw_deg'] for r in part),3),
                    median_peak_side_cm=round(100*statistics.median(r['side_m'] for r in part),3),
                    yaw_over_10=sum(r['yaw_deg']>10 for r in part),passed_with_yaw_over_10=sum(r['yaw_deg']>10 and r['success'] for r in part),
                    finished_outside_position=sum(r['completed'] and r['tail_x']>.1 for r in part)))
        write('mismatch',mismatch)
        paired.append(compare('equal to unequal motors at 1 ms',fine,m))
    sizing=[]
    for lo,hi in [(0,.25),(.25,.35),(.35,.5),(.5,.75),(.75,2)]:
        def ratio(i):
            r=cases[i]
            return float(r['torque'])/(float(r['radius'])*9.81*(float(r['mass'])+float(r['payload'])))
        indices=[i for i in wide if lo<ratio(i)<=hi]
        sizing.append(dict(lower_exclusive=lo,upper_inclusive=hi,n=len(indices),
            planar=sum(a[i]['success'] for i in indices),gazebo=sum(wide[i]['success'] for i in indices)))
    write('drive_ratio',sizing)
    print('Peak gear excursion beyond modeled limit, in degrees',
        max((wide[i]['gap_fraction']-1)*math.degrees(float(cases[i]['lash']))*.5 for i in wide))
    print('Complete controller samples in population',sum(r['frames'] for r in wide.values()))
    write('summary',[stats(k,d) for k,d in panels.items()])
    write('matched',paired)
    write('by_condition',details)
    write('disagreements',[dict(id=i,scenario=cases[i]['scenario'],planar=a[i]['success'],gazebo=wide[i]['success'],planar_peak=a[i]['peak_deg'],gazebo_peak=wide[i]['peak_deg'],gazebo_warning=wide[i]['first_alarm']) for i in a if a[i]['success']!=wide[i]['success']])
    for t in ['summary','by_condition','matched']:print(Path(f'results/{t}.csv').read_text())
if __name__=='__main__':main()
