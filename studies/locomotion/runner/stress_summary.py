from assess import *
def stress(g):
    main=read(g,'motion')
    a=main[main.id.mod(12).isin([0,2,5])]
    s=read(g,'stress')
    assert np.array_equal(a.id,s.id)
    s['load']=np.array(loads)[s.id//12%5]
    j=s.id%12
    complete=(s.fault==0)&(s.physical_stop==0)&(s.seconds==10)
    assert (complete==s.completed).all() and s.max_drive.max()<=1
    action=np.select([j==0,j==2],[(s.furthest_x>=.336)&(s.furthest_x-s.final_x>=.336),(s.progress>=.70)&(s.at_brake>=.26)&(s.brake_m<=.34)&(s.brake_time<=1.8)],s.progress>=.728)
    match=complete & action & (s.end_xy<=.20)&(s.end_heading<=12)&(s.path_rmse<=.18)&(s.heading_rmse<=16)&(s.speed_rmse<=.15)&(s.rate_rmse<=.55)&(s.tail_deg<=2.5)&(s.tail_speed<=.075)&(s.tail_rate<=.22)
    assert (match==s.success).all()
    for i,name in zip([0,2,5],['Reversal','Lost command','Push in bend']):
        v=s[j==i]
        for k in ['All']+loads:
            w=v if k=='All' else v[v.load==k]
            z=w[w.completed==1]
            yield dict(group=g,scenario=name,load=k,**stats(w),overrun_p50=z.brake_m.median() if i==2 else None,
             overrun_p95=z.brake_m.quantile(.95) if i==2 else None,dwell_start_p50=z.brake_time[z.brake_time<99].median() if i==2 else None)
if __name__=='__main__':
    out=[];pair=[]
    for g in ['test','gztest']:
        out.extend(stress(g))
        t,_,_=load(g)
        for (name,k),v in t.groupby(['scenario','load']):
            pair.append(dict(group=g,scenario=name,load=k,**stats(v)))
    put('stress',out);put('paired',pair)
