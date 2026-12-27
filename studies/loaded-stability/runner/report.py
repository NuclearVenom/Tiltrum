from pathlib import Path
from shutil import which
from playwright.sync_api import sync_playwright
import csv,sys,json
R=Path('results')
def data(k):
    with (R/(k+'.csv')).open() as f:return list(csv.DictReader(f))
g={'test':'Reduced','gztest':'Gazebo'}
o={(r['panel'],r['layout'],r['policy']):r for r in data('outcomes')}
err={(r['panel'],r['layout']):r for r in data('errors')}
cases=data('cases')
def n(x):return f'{int(x):,}'
def pct(x):return f'{float(x):.2f}%'
def table(head,rows,kind='tight',highlight=()):
    out='<table class="'+kind+'"><thead><tr>'+''.join('<th>'+x+'</th>' for x in head)+'</tr></thead><tbody>'
    for j,row in enumerate(rows):
        out+=('<tr class="focus">' if j in highlight else '<tr>')+''.join('<td>'+str(t)+'</td>' for t in row)+'</tr>'
    return out+'</tbody></table>'
css="""
@page{size:A4;margin:0}*{box-sizing:border-box}
:root{--ink:#153047;--teal:#006960;--line:#c5d7df;--muted:#476173;--plum:#814224}
body{margin:0;font:10.45pt/1.34 'Liberation Sans',Arial,sans-serif;color:#193347;background:#e3e9ed;font-variant-numeric:tabular-nums}
section{background:white;margin:auto;width:210mm;height:296.8mm;position:relative;padding:12mm 16mm 16mm;break-after:page}
section:last-child{break-after:auto}
@media screen{section{margin:18px auto;box-shadow:0 3px 15px #163b481f}}
header,footer{display:flex;justify-content:space-between;letter-spacing:.7pt;color:var(--muted);font-size:8pt;font-weight:700}
header{border-bottom:1.3pt solid var(--ink);padding-bottom:2.8mm;margin-bottom:5.6mm}
footer{position:absolute;bottom:9mm;left:16mm;right:16mm;border-top:.8pt solid var(--line);padding-top:2.5mm}
header b,footer b,.label{color:var(--teal)}
.label{font-weight:bold;font-size:9.4pt;letter-spacing:1.1pt;text-transform:uppercase;margin:0 0 2mm}
h1,h2,h3,p{margin:0}
h1,h2{font:700 26pt/1.04 'Liberation Serif',serif;letter-spacing:-.6pt;color:var(--ink)}
h1{font-size:30pt}
.lead{font-size:11.6pt;line-height:1.3;color:#334f60;margin:2.9mm 0 3.6mm}
h3{font-size:12.7pt;line-height:1.23;margin:4mm 0 1.4mm;color:var(--ink)}
p{margin-bottom:2.5mm}p:last-child{margin-bottom:0}
.small{color:var(--muted);font-size:9.3pt;line-height:1.31}
.box{background:#e9f5f1;border-left:1mm solid var(--teal);padding:2.85mm 4.2mm;margin:3.3mm 0}
.risk{background:#fff2e5;border-color:#b76129}.risk b{color:var(--plum)}
strong{color:var(--teal)}
table{border-collapse:collapse;width:100%;line-height:1.26;font-size:10.05pt;margin:2.7mm 0 3.2mm}
td,th{padding:2mm 2.1mm;text-align:right;border-bottom:1px solid var(--line);white-space:nowrap}
th{color:white;background:var(--ink);font-size:9.45pt;border:none}
tr:nth-child(even) td{background:#f1f6f8}tr.focus td{background:#e1f3ee;color:#005e58;font-weight:700}
td:first-child,th:first-child{text-align:left}
.tight td,.tight th{padding:1.32mm 1.85mm;font-size:9.6pt}
.plain td{white-space:normal;text-align:left;vertical-align:top}.plain td:first-child{width:23%;font-weight:bold;color:var(--ink)}.plain th{text-align:left}
.bars{margin:4mm 0}.bars div{margin:2mm 0;display:grid;grid-template-columns:31mm 1fr 1fr;gap:4.5mm;font-size:10pt;align-items:center}
.bars .bar{position:relative;background:#e8eff1;height:5mm;margin-right:15mm}
.bar i{background:#227c74;height:100%;display:block}.bar.blue i{background:#406b8e}
.bar b{position:absolute;right:-15mm;top:0;font-size:9.55pt}.barhead{color:var(--muted);font-size:9.25pt}
.cards{display:flex;gap:3mm;margin:4mm 0}.cards div{background:#eef5f6;padding:3.1mm;flex:1;border-top:1mm solid var(--teal);font-size:9.55pt;line-height:1.3}
.cards b{display:block;font-size:18pt;color:var(--teal);letter-spacing:-.55pt;margin-bottom:.9mm}
code{font:9pt 'Liberation Mono',monospace}a{color:var(--teal);text-decoration:none}
"""
css+="""
.label{font-size:8.5pt;text-transform:uppercase;letter-spacing:1.2pt;font-weight:bold;margin-bottom:2.6mm}
h1{font-size:28pt}h2{font-size:25pt}.box{margin:3.4mm 0}
svg{display:block;width:100%;margin:2mm 0}svg text{font:12px 'Liberation Sans';fill:#476173}
#p3 .tight td,#p3 .tight th{font-size:9.25pt;padding:1.12mm 1.55mm}
#p2 .legend{font-size:9.4pt;color:#476173}
"""
pages=[]
def page(tag,label,title,content):
    n=len(pages)+1
    h='h1' if n==1 else 'h2'
    pages.append(f'''<section id="p{n}"><header><b>TWO-WHEEL BALANCE &nbsp; / &nbsp; LOADED STABILITY</b><span>{tag.upper()}</span></header><main><div class="label">{label}</div><{h}>{title}</{h}>{content}</main><footer><span>UNO &nbsp; / &nbsp; 200 HZ &nbsp; / &nbsp; SIMULATION STUDY</span><b>26 DEC 2026 &nbsp; &nbsp; {n:02d} / 04</b></footer></section>''')
css+="""
#p1 .tight td,#p1 .tight th{font-size:9.4pt;padding:1.6mm 1.45mm}
#p2 .tight td,#p2 .tight th{padding:1.1mm 1.6mm}
svg circle:hover{stroke:#70223d;stroke-width:4px;opacity:1}
#p3 .tight td,#p3 .tight th{padding:1.6mm 1.8mm}
"""
def compare():
    rows=[]
    for k in g:
        for policy,title in [('all','All requests'),('prior','Mass limit'),('proof','+ Loaded checks'),('allow','+ Center of mass')]:
            r=o[k,'All',policy]
            rows.append([g[k] if policy=='all' else '',title,n(r['admitted']),pct(r['admit_pct']),n(r['passed']),pct(r['pass_pct']),r['stops']])
    return table(['Engine','Policy','Starts','Admitted','Passed','Pass rate','Stops'],rows,'tight',[3,7])
def blocks():
    rows=[]
    for k in g:
        r=o[k,'All','allow'];b=o[k,'All','prior']
        rows.append([g[k],n(int(b['passed'])-int(r['passed'])),int(b['stops'])-int(r['stops']),pct(r['kept_pct']),pct(r['stop_pct']),f"{float(r['stop_low']):.2f}–{float(r['stop_high']):.2f}%"])
    return table(['Engine','Passes lost','Stops excluded','Retained¹','Stop rate','95% interval'],rows)
page('Results','01 &nbsp; / &nbsp; New robot designs','Testing a loaded two-wheel robot',f"""
<p class="lead">On unseen robots, a loaded check and a center-of-mass estimate reduced the number of emergency stops in both simulators. They also turned away many loads that balanced successfully. The extra position rule showed a benefit only in the reduced model.</p>
<div class="cards"><div><b>1,584</b>New robot designs across both simulators</div><div><b>2,963</b>Payloads with a position estimate after the checks</div><div><b>32 seconds</b>Recorded motion per complete check, including the unloaded reference</div></div>
<h3>Which starts would each policy admit?</h3>
<p>Calibration qualified 1,442 of 1,536 reduced designs and 45 of 48 Gazebo designs. Each had four payloads and two new starts per payload. We also simulated rejected loads to measure missed opportunities.</p>
{compare()}
<p class="small">Each row adds a filter to the one above. Pass rate is conditional on admission. Stops are a subset of failures. The balance controller and trajectories do not change between policies.</p>
<h3>What changed from the previous mass limit?</h3>
{blocks()}
<p class="small">¹ Retained is the fraction of all successful starts kept by the full policy. Stop rates use admitted starts. The percentile intervals resample entire robot designs 10,000 times. Only two admitted starts reached a stop per simulator, too few to establish a reliable risk bound.</p>
<div class="box risk"><b>Decision for builders.</b> Treat the position estimate as diagnostic. In Gazebo the center-of-mass rule rejected 44 starts after the loaded checks. All 44 would have passed. Neither the combined screen nor a successful check certifies a working load.</div>
""")
def scatter():
    s='<svg viewBox="0 0 670 248" role="img" aria-label="Estimated height versus simulated height, in millimeters">'
    for i,k in enumerate(g):
        ox=47+335*i
        s+=f'<text x="{ox}" y="14" style="font-weight:bold">{g[k]} · {n(err[k,"All"]["estimates"])} estimates</text>'
        for v in [0,350,700,1050,1400]:
            x=ox+255*v/1400;y=209-181*v/1400
            s+=f'<path d="M{x} 28V209M{ox} {y}h255" stroke="#c5d7df"/><text x="{x}" y="226" text-anchor="middle">{v}</text><text x="{ox-6}" y="{y+4}" text-anchor="end">{v}</text>'
        s+=f'<path d="M{ox} 209l255 -181" stroke="#092337" stroke-width="1.5" stroke-dasharray="4 3"/>'
        s+=f'<text x="{ox+128}" y="244" text-anchor="middle">Actual height (mm)</text>'
        for r in cases:
            if r['panel']!=k or r['estimated']!='1':continue
            z=float(r['z']);up=float(r['up'])
            color='#007a69' if r['slot'] in ('0','1') else '#b35111'
            s+=f'<circle cx="{ox+255*z/1.4:.1f}" cy="{209-181*up/1.4:.1f}" r="{1.75 if i==0 else 3.2}" fill="{color}" opacity="{.32 if i==0 else .78}"><title>Robot {r["design"]} · {r["layout"]} · actual {z*1000:.1f} mm · estimate {up*1000:.1f} mm</title></circle>'
    return s+'</svg>'
def errors():
    rows=[]
    for k in g:
        for layout in ['All','Low','High','Offset','Moving']:
            r=err[k,layout]
            rows.append([g[k] if layout=='All' else '',layout,n(r['estimates'])]+[f'{float(r[f]):.1f}' for f in ['mae_up_mm','p90_up_mm','mae_forward_mm','p90_forward_mm']])
    return table(['Engine','Mount','Count','Height MAE','Height P90','Fore–aft MAE','Fore–aft P90'],rows,'tight',[0,5])
page('Estimation','02 &nbsp; / &nbsp; Position relative to the wheel axle','Where was the payload mounted?',f"""
<p class="lead">The estimator ranked the higher of two equal-mass centered loads correctly in 1,151 of 1,151 reduced pairs and 36 of 37 Gazebo pairs with two estimates.</p>
{scatter()}
<p class="small">The vertical axis is estimated height in millimeters. The diagonal represents perfect agreement. <b style="color:#007a69">Teal</b> shows fixed centered loads and <b style="color:#a14c17">orange</b> shows fixed offsets or moving loads.</p>
<h3>Absolute errors in millimeters</h3>
{errors()}
<p class="small">MAE is the mean absolute error. P90 is the 90th percentile of absolute error. The moving reference is the prescribed endpoint after the slide. Results exclude loads without an estimate. Most loads were centered, so the overall fore–aft error is optimistic for offset cargo.</p>
<div class="box"><b>Offset direction.</b> The estimated sign was correct for 533 of 533 noncentered reduced loads and 12 of 12 in Gazebo. Average fore–aft errors on these subsets were 3.8 and 5.0 mm, respectively. The largest individual height errors across all layouts were 183 and 148 mm.</div>
""")
def table3():
    rows=[]
    for k in g:
        for name in ['Low','High','Offset','Moving']:
            r=o[k,name,'allow'];p=o[k,name,'prior']
            rows.append([g[k] if name=='Low' else '',name,n(p['admitted']),n(p['stops']),n(r['admitted']),n(r['passed']),n(r['stops'])])
    return table(['Engine','Mount','Mass only','Stops','Full policy','Passed','Stops'],rows)
page('Failures','03 &nbsp; / &nbsp; Verification and residual risk','When a loaded check misses a fall',f"""
<p class="lead">The checks test the load on a level reference floor. The later trials vary battery voltage, traction, slope and starting lean. A successful release on one surface cannot establish recovery on another.</p>
<h3>During the check</h3>
<p>The mass filter admitted 2,956 reduced-model loads and 90 Gazebo loads. The software checked the two directions in order and stopped after a failed phase. That yielded 5,847 and 179 attempted loaded releases, respectively. All 2,875 and 88 loads that passed the measurement checks also met the simulator’s settling criteria in both directions.</p>
<div class="box risk"><b>A release can itself be hazardous.</b> On Gazebo design 11, the early limit tripped at 0.530 s on the first loaded release. The simulated continuation crossed a physical stop at 0.870 s. The 340 ms interval illustrates a warning opportunity. A catch after torque cutoff was not simulated.</div>
<h3>During independent deployment trials</h3>
{table3()}
<p class="small">The mass-only and full-policy columns count admitted starts. Stop columns belong to the preceding policy. No trial refused in the measurement phase earns deployment credit.</p>
<h3>Four emergency stops remained after screening</h3>
<p>Both reduced-model stops occurred on weak drives. One had a low load and one a high load. In Gazebo both involved high centered cargo. Design 21 carried a load at 729 mm and the algorithm estimated 711 mm. Design 36 carried one at 826 mm and the estimate was 974 mm. Even an overestimate can leave too little recovery margin.</p>
<p><b>Practical implication.</b> Verification should also measure actuator reserve under realistic disturbances before the user relies on it outside a fixture. A mass and height rule alone cannot predict every interaction between grip, lag, backlash and lean.</p>
""")
page('Implementation','04 &nbsp; / &nbsp; Arduino Uno and methods','A separate check before deployment',f"""
<p class="lead">Start with the original six-byte profile. Supply measured empty and payload mass, wheel radius and a known load class. The robot estimates payload height and fore–aft displacement from its IMU and wheel encoders. No extra position sensor is assumed.</p>
<h3>What runs on the Uno?</h3>
{table(['16 MHz ATmega328P build','Flash, bytes','Static RAM, bytes','Flash left'],[['Loaded serial bench','22,816','305','9,440'],['Mass-gated drive harness','20,698','184','11,558']],'',[0])}
<p class="small">Separate firmware builds, Arduino AVR Boards 1.8.8, avr-g++ 7.3. These are replay and size tests. They exclude motor hardware, sensor fusion, the user application and a safety watchdog. Stack use in the timing probe peaked at 398 bytes.</p>
<p>Six recorded checks in an AVR emulator matched desktop commands, coordinates and decisions. Across 38,400 active ticks the median was 0.923 ms and maximum 1.438 ms at 200 Hz. Final inference took 15.4–15.9 ms and runs only when disarmed.</p>
<h3>How the observer works</h3>
<p>After a guarded 10 s fit, capture two empty releases of 6 s and two loaded releases of 10 s, each pair starting at +3.5° and −3.5°. Compare integrated pitch and wheel motion over the first 280 ms. A small neural network predicts the payload height and the unloaded first moment per unit empty mass. The shift in equilibrium pitch gives the fore–aft coordinate.</p>
<p>A separate settling test checks travel, motion, motor effort, stability warnings and repeatability. A final rule limits the payload’s estimated vertical first moment relative to the empty chassis. The 3,688 bytes of network constants stay in program memory.</p>
<h3>Scope of the experiment</h3>
<p>Training used 5,177 complete development loads and held out 1,748 development loads by robot ID. The evaluation used separate designs. After a 6 s development pilot, the loaded checks were extended to allow the moving cargo to settle. Dynamics ran independently of the observer, whose decisions were replayed on recorded sensor streams.</p>
<p class="small">Both engines used 1 ms physics with 5 ms feedback. A stop means pitch error or roll exceeded 35° or travel exceeded 3 m. A pass required completion, travel within 0.75 m and last-second RMS position, speed and pitch error within 0.10 m, 0.06 m/s and 2°. The reduced model omits roll. Gazebo Harmonic used DART with ROS 2 Jazzy.</p>
<div class="box risk"><b>Simulation only.</b> These estimates apply to modeled compact loads in the pitch plane. Keep a catch fixture, independent cutoff, and mechanical, current and thermal limits. No real robot was tested.</div>
""")
doc='<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Loaded stability and center of mass</title><style>'+css+'</style></head><body>'+''.join(pages)+'</body></html>'
Path('loaded.html').write_text(doc)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path=which('chromium'),args=['--no-sandbox'])
    docview=browser.new_page();docview.set_content(doc);docview.emulate_media(media='print')
    margins=docview.evaluate("""()=>Array.from(document.querySelectorAll("section"),e=>Math.round((e.querySelector("footer").getBoundingClientRect().top-e.querySelector("main").getBoundingClientRect().bottom)/3.78))""")
    overflow=docview.evaluate("""()=>Array.from(document.querySelectorAll("table")).filter(x=>x.clientWidth>x.parentElement.clientWidth+2).length""")
    print('Content margins in mm',margins,'Overflow',overflow)
    if '--preview' not in sys.argv:assert min(margins)>=2 and not overflow
    docview.pdf(path='loaded.pdf',prefer_css_page_size=True,print_background=True,tagged=True,outline=True)
    browser.close()
