"""Offline HTML with a printable edition. Uses the audited paired summaries."""
from pathlib import Path
import csv, json, shutil,sys
from jinja2 import Environment,FileSystemLoader
def records(name):
    def number(x):
        try:return int(x)
        except ValueError:
            try:return float(x)
            except ValueError:return x
    with open('results/'+name+'.csv') as f:
        return [{k:number(v) for k,v in row.items()} for row in csv.DictReader(f)]
def render():
    pairs=records('paired');summaries=records('summary');matrix=records('matrix')
    engines=['Reduced model','ROS 2 + Gazebo']
    src=['test','gztest']
    def both(group,name):
        return [next(a for a in pairs if a['group']==g and a['comparison']==group and a['scope']==name) for g in src]
    def main(name):return both('primary',name)
    def stress(name):return both('stress',name)
    def hint(name):return both('preview',name)
    env=Environment(loader=FileSystemLoader('.'))
    env.filters.update(num=lambda x:f'{x:,}',pct=lambda x:f'{x:.1f}%',pp=lambda x:f'{x:+.1f}',cm=lambda x:f'{x*100:.1f}',sec=lambda x:f'{x:.2f}')
    html=env.get_template('comparison.j2').render(main=main,engines=engines,stress=stress,hint=hint,abl=both('ablation','Sliding'),
         summary=[next(x for x in summaries if x['group']==g) for g in src],matrix=json.dumps([[x for x in matrix if x['group']==g] for g in src],separators=(',',':')))
    out=Path('comparison')
    out.with_suffix('.html').write_text(html)
    from playwright.sync_api import sync_playwright
    with sync_playwright() as p:
        b=p.chromium.launch(executable_path=shutil.which('chromium'),args=['--disable-dev-shm-usage','--no-sandbox'])
        page=b.new_page(viewport={'width':1000,'height':1200})
        errors=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.set_content(html)
        page.emulate_media(media='print')
        print('print clearances',page.evaluate('''()=>[...document.querySelectorAll("section")].map(s=>s.querySelector("footer").offsetTop-s.querySelector("main").offsetTop-s.querySelector("main").offsetHeight)'''))
        assert page.evaluate("() => [...document.querySelectorAll('section')].every(s=>s.querySelector('footer').offsetTop-s.querySelector('main').offsetTop-s.querySelector('main').offsetHeight>7)")
        page.pdf(path=str(out.with_suffix('.pdf')),print_background=True,prefer_css_page_size=True)
        page.emulate_media(media='screen')
        for load in ['Empty','Low','High','Offset','Sliding','All']:
            page.locator('select').select_option(load)
            assert page.locator('#rows tr').count()==12 and 'NaN' not in page.locator('#rows').inner_text()
        page.set_viewport_size({'width':390,'height':844})
        assert page.evaluate('document.documentElement.scrollWidth<=390')
        assert not errors,errors
        b.close()
if __name__=='__main__':render()
