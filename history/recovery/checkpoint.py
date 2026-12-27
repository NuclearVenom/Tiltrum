"""Retrospective, fixed-time check after the combined disturbances have ended."""
from compare import *
from timings import get_trace
p=read_csv(RES/'cases.csv')
a=read_csv(RES/'main.csv')
rows=[]
for method,kind in [(BASE,23),(FULL,22)]:
    b=a[(a.method==method) & (a.scenario=='Combined stress')]
    for r in b.itertuples():
        if r.seconds<=3.5:continue
        t=get_trace(p,r.id,kind).iloc[700]
        assert t.t==3.5
        fall=r.peak_deg>35
        rows.append([method,r.id,t.margin,t.warning,t.estimate_deg,t.gyro,t.cmd,
                     int(fall and r.seconds<=4.5),int(fall),r.success])
d=pd.DataFrame(rows,columns='method id margin warning estimated_deg gyro cmd fall_next_second later_fall success'.split())
d.to_csv(RES/'checkpoint.csv',index=False)
z=d.groupby(['method',pd.cut(d.margin,[-np.inf,0,.25,.5,np.inf])],observed=True).agg(
    n=('id','size'),falls_1s=('fall_next_second','sum'),all_later_falls=('later_fall','sum'),passes=('success','sum'))
z.to_csv(RES/'reserve_bins.csv')
print(z.to_string())
