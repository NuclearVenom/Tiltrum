"""Self-contained local trajectory explorer with a matching print edition."""
import json,shutil
from pathlib import Path
from jinja2 import Environment,FileSystemLoader
from assess import *
names=['Forward','Reverse','Brake','Pivot +90°','Pivot −180°','Moving turn','Circle','Figure eight','Uphill','Downhill','Round bump','Square sill']
def records(n):
    return pd.read_csv('results/'+n+'.csv').to_dict('records')
def pct(x):return f'{x:.1f}%'
def num(x):return f'{int(x):,}'
def get(g):
    d=read(g,'motion').set_index('id')
    c=read(g,'motion',True).set_index('id')
    a=read(g,'pose')
    assert set(a.id)==set(range(60))
    result=[]
    for j,p in a.groupby('id'):
        assert abs(d.seconds[j]-p.time.iloc[-1])<.051 and np.allclose(np.diff(p.time),.05)
        # Keep full 20 Hz snapshot cadence. Integer units of 1/10000 SI.
        vals=p[['time','x','y','yaw','rx','ry','rh','speed','rate']].to_numpy()
        result.append(dict(points=np.rint(vals*1e4).astype(int).tolist(), mass=round(c.mass[j]+c.wheels[j],3),load=round(c.payload[j],3),
            passed=int(d.success[j]),end=round(d.end_xy[j]*100,2),error=round(d.end_heading[j],2),speed=round(d.speed_rmse[j],3),complete=int(d.completed[j])))
    return result
def main():
    env=Environment(loader=FileSystemLoader('.'));env.filters.update(pct=pct,num=num)
    def both(n,**filters):
        s=[d for d in records(n) if all(d[k]==v for k,v in filters.items())]
        return [next(d for d in s if d['group']==g) for g in ['test','gztest']]
    r=[(name,both('breakdowns',axis='scenario',name=k)) for k,name in zip(routes,names)]
    a=[(name,both('breakdowns',axis='load',name=k)) for k,name in zip(loads,['Empty','Low, centered','High, centered','Fixed offset','Sliding'])]
    b=[(name,both('stress',scenario=name,load='All')) for name in ['Reversal','Lost command','Push in bend']]
    cases=[get(g) for g in ['test','gztest']]
    html=env.get_template('report.html.j2').render(engines=['Reduced model','ROS 2 + Gazebo'],summary=both('summary'),tasks=r,loads=a,
           stress=b,brakes=both('braking'),example=json.dumps(cases,separators=(',',':')))
    file=Path('locomotion.html');file.write_text(html)
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        b=p.chromium.launch(executable_path=shutil.which('chromium'),args=['--disable-dev-shm-usage','--no-sandbox'])
        page=b.new_page(viewport={'width':1050,'height':1200})
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.set_content(html)
        page.emulate_media(media='print')
        boxes=page.evaluate('''() => [...document.querySelectorAll("section")].map(x=>[Math.round(x.querySelector("main").offsetHeight),x.querySelector("footer").offsetTop-x.querySelector("main").offsetTop])''')
        print('page content / footer boundary',boxes)
        assert all(a<b-7 for a,b in boxes)
        page.pdf(path='locomotion.pdf',print_background=True,prefer_css_page_size=True)
        page.evaluate('''()=>{for(let g=0;g<2;g++)for(let k=0;k<5;k++)for(let j=0;j<12;j++){
           pick[0].selectedIndex=g;pick[1].selectedIndex=j;pick[2].selectedIndex=k;render();
           if(document.querySelectorAll("polyline").length!==6||document.querySelector("#plots").innerHTML.includes("NaN"))throw Error("trace");
        }}''')
        assert not errors,errors
        print('120 traces verified')
        b.close()
if __name__=='__main__':main()
