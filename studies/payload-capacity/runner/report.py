from assess import R,read
from pathlib import Path
from playwright.sync_api import sync_playwright
from shutil import which
import sys
def data(f):return read(R/(f+'.csv'))
A={(r['panel'],r['stratum'],r['context'],r['kind'],r['policy']):r for r in data('admission')}
B={(r['panel'],r['stratum'],r['kind']):r for r in data('accuracy')}
T={(r['panel'],r['kind']):r for r in data('repeat_summary')}
Q={(r['panel'],r['context'],r['layout']):r for r in data('conditions')}
residual={(r['panel'],r['context'],int(r['margin_pp'])):r for r in data('residual')}
accounts={r['panel']:r for r in data('accounting')}
groups=[k for k in ('test','gztest') if k in accounts]
if '--preview' not in sys.argv:assert len(groups)==2
names={'test':'Reduced','gztest':'Gazebo','centered':'Centered','shifting':'Offset / moving','fixed40':'Fixed 40%','estimate':'Estimated','all':'All loads'}
def num(x):return f'{int(x):,}'
def pct(x):return '—' if x=='' else f'{float(x):.2f}%'
def gate(g,policy='estimate',context='ladder',kind='both',stratum='all'):
    return A[g,stratum,context,kind,policy]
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
    pages.append(f'''<section id="p{n}"><header><b>TWO-WHEEL BALANCE &nbsp; / &nbsp; PAYLOAD CAPACITY</b><span>{tag.upper()}</span></header><main><div class="label">{label}</div><{h}>{title}</{h}>{content}</main><footer><span>UNO &nbsp; / &nbsp; 200 HZ &nbsp; / &nbsp; SIMULATION STUDY</span><b>26 DEC 2026 &nbsp; &nbsp; {n:02d} / 05</b></footer></section>''')
css+="""
#p1 .tight td,#p1 .tight th{font-size:9.4pt;padding:1.6mm 1.45mm}
#p4 .tight td,#p4 .tight th{font-size:9.3pt;padding:1.16mm 1.5mm}
.stack{height:7mm;display:flex;font-weight:bold;font-size:9.5pt;align-items:stretch;color:white}
.stack span{display:flex;align-items:center;justify-content:center}
.line{display:grid;grid-template-columns:34mm 1fr;align-items:center;margin:2.6mm 0;font-weight:600;font-size:10pt}
"""
def outcomes(context):
    rows=[]
    for g in groups:
        for m in ['all','fixed40','estimate']:
            r=gate(g,m,context)
            rows.append([names[g] if m=='all' else '',names[m],num(r['accepted']),num(r['passes']),num(r['stops']),pct(r['pass_pct']),pct(r['retained_pct'])])
    return table(['Engine','Policy','Admitted','Passed','Stops','Pass rate¹','Retained²'],rows,'tight',[2,5])
def interval(g):
    r=gate(g)
    return [names[g],pct(r['admitted_pct']),num(r['withheld_pass']),num(r['withheld_stops']),pct(r['stop_pct']),f"{float(r['stop_low']):.2f}–{float(r['stop_high']):.2f}%"]
def qual(g):
    t=accounts[g]
    return num(t['qualified'])+' of '+num(t['assigned'])
def distributions():
    text=''
    for k in ['centered','shifting']:
        a=B['test','all',k]
        text+='<div class="line"><span>'+names[k]+'</span><div class="stack">'
        for j,col in enumerate(['#546374','#577991','#396890','#147b86','#006255']):
            width=100*int(a['cap_'+str(20*j)])/int(a['qualified'])
            text+=f'<span style="background:{col};width:{width}%">'+(f'{20*j}%' if width>=9 else '')+'</span>'
        text+='</div></div>'
    return text
def accuracy():
    rows=[]
    for g in groups:
        for k in ['centered','shifting']:
            b=B[g,'all',k]
            rows.append([names[g],names[k]]+[num(b['cap_'+str(t)]) for t in range(0,81,20)]+[num(b['over']),num(b['under'])])
    return table(['Engine','Load class','0%','20%','40%','60%','80%','High¹','Low¹'],rows)
def repeat():
    rows=[]
    for g in groups:
        for k in ['centered','shifting']:
            r=T[g,k]
            rows.append([names[g],names[k],num(r['limits']),num(r['starts']),num(r['stops']),pct(r['pass_pct']),num(r['limits_failed'])])
    return table(['Engine','Load class','Limits','Starts','Stops','Passed','Failed ≥1²'],rows)
def risks():
    for key, (total, stopped) in {
        ('test','ladder',0):(1420,23),('gztest','ladder',0):(47,4),
        ('test','repeats',0):(1420,41),('gztest','repeats',0):(47,8)
    }.items():
        if key[0] in groups:
            assert tuple(int(residual[key][k]) for k in ['designs','designs_any_stop'])==(total,stopped)
    for group, starts, stops in [('test',8642,4),('gztest',300,3)]:
        if group in groups:
            assert tuple(int(residual[group,'ladder',20][k]) for k in ['starts','stops'])==(starts,stops)
    rows=[]
    for g in groups:
        for group in ['standard','weak']:
            for k in ['centered','shifting']:
                r=B[g,group,k]
                rows.append([names[g],group.title(),names[k],num(r['qualified']),num(r['nonzero']),num(r['with_stop']),pct(r['design_stop_pct'])])
    return table(['Engine','Drive set','Load class','Qualified','Positive','Any stop','Risk¹'],rows)
def layouts():
    rows=[]
    for g in groups:
        for n in ['Low load','High load','Off-center','Sliding load']:
            r=Q[g,'transfer',n]
            rows.append([names[g],n,num(r['n']),num(r['admitted']),num(r['success']),num(r['stops']),num(r['baseline_stop'])])
    return table(['Engine','Layout','Requests','Admitted','Passed','Stops','All-load stops'],rows)
def severe():
    return table(['Engine','Severe starts','Stops if all run','Inside mass limit','Stops inside limit'],[[names[g]]+[num(Q[g,'severe','Combined stress'][s]) for s in ['n','baseline_stop','within','within_stop']] for g in groups])
page('Results','01 &nbsp; / &nbsp; Automatic post-calibration estimates','How much can a two-wheel robot carry?',f"""
<p class="lead">The controller estimates two provisional limits from unloaded release data. It retained 65.02% of successful starts in the reduced-model sweep while screening out 1,785 of the 1,813 starts that reached a physical stop.</p>
<div class="cards"><div><b>69.7%</b>Mean centered limit as a fraction of empty weight</div><div><b>25.6%</b>Mean offset or moving limit as a fraction of empty weight</div><div><b>2 bytes</b>Added to the four-byte balance coefficient for the two limits</div></div>
<p class="small">Averages include zero recommendations across all 1,450 qualified reduced designs. The robot’s mass, including its wheels, must be supplied to convert percentages into grams.</p>
<h3>Four mass levels on previously unseen robots</h3>
<p>In the reduced model, {qual('test')} designs passed calibration. In ROS 2 Jazzy with Gazebo Harmonic, 48 of 48 passed. Each qualified chassis received 16 loaded starts. Every proposed rejection was run in simulation so its outcome could be checked.</p>
{outcomes('ladder')}
<p class="small">¹ Passed among admitted starts. &nbsp;² Share of all otherwise successful starts the policy kept. A fixed 40% policy admits both lower levels regardless of robot or layout. Physical stops are a subset of failures. All three policies use the same balance feedback.</p>
<h3>What did the estimated limits reject?</h3>
{table(['Engine','Admitted','Good withheld','Stops withheld','Stop rate','95% interval'],[interval(g) for g in groups])}
<p class="small">The stop rate is conditional on admission. Percentile intervals resample complete chassis 10,000 times, keeping all loads together. A zero-width interval with no observed stops cannot establish zero risk. Robots are independent draws from the same modeled family, with different samples in each simulator.</p>
<div class="box risk"><b>Decision.</b> Use these numbers to plan supervised proof tests. A nonzero estimate cannot establish a rated working load. At the predicted limits, 10 of 336 extra Gazebo starts reached a physical stop. Use a catch fixture and an independent shutdown.</div>
""")
page('Capacity','02 &nbsp; / &nbsp; What the estimator returns','Two limits for the same chassis',f"""
<p class="lead">The model chooses 0%, 20%, 40%, 60% or 80% of unloaded mass. Zero withholds all positive loads for that class. An 80% result is the ceiling of this experiment.</p>
<h3>Recommendations by load class</h3>
<p class="small">Each bar represents the 1,450 qualified reduced-model designs. Segments run from 0% to 80% left to right. The table gives chassis counts in each segment.</p>
{distributions()}
{accuracy()}
<p class="small">¹ High and Low are estimates above or below the observed limit. Both layouts in a class must pass at every step up to the observed limit. A failure at 40% therefore caps the observed result at 20%, even if a higher step passed. This test does not establish safety at every intermediate mass.</p>
<h3>What happened at the exact proposed limit?</h3>
<p>A supplementary check tested each nonzero estimate in four additional launches. The two layouts each received starts in both pitch directions, with fresh noise, initial gear position, grade, voltage, grip and lean. The same predictions were used throughout.</p>
{repeat()}
<p class="small">² Number of proposed limits with at least one failed start, including settling failures. One robot can contribute to both classes. These repeats are separate from the main sweep.</p>
<div class="box"><b>Example from the emulated Uno.</b> One simulated profile returned 60% for a fixed centered load and 20% for an offset or moving load. At a user-entered empty mass of 2,041 g these become 1,224 g and 408 g after rounding down. A proposed 500 g load exceeds the second estimate by 92 g.</div>
<h3>Why an empty weight is necessary</h3>
<p>Proportional changes to mass, inertia and motor torque can produce similar unloaded motion. Pitch and encoder data provide evidence of control authority relative to mass. An external measurement supplies the absolute scale.</p>
""")
page('Transfer test','03 &nbsp; / &nbsp; Ordinary and severe starts','Testing new payload requests',f"""
<p class="lead">In four new scenarios per qualified robot, cargo weighed 40–80% of the bare body mass. The estimator still used total empty mass, including wheels.</p>
{outcomes('transfer')}
<p class="small">¹ Success among admitted requests. &nbsp;² Share of otherwise successful starts retained. An unknown or severe operating condition cannot receive a positive recommendation.</p>
<h3>How load placement changed the outcome</h3>
{layouts()}
<p>All nine stops among accepted loads across both simulators involved high-mounted cargo. Empty and push-only runs were separate diagnostics.</p>
<h3>When a mass limit is insufficient</h3>
<p>Combined stress added a push, moving cargo, poor grip, weaker motors and delay. The external condition flag excluded every start. The last two columns show what a mass check alone would miss.</p>
{severe()}
<div class="box risk"><b>External interlock.</b> Verify the floor, mount, battery and drive health independently before release. The estimator cannot anticipate a push or prevent a fall if the motors run out of torque.</div>
""")
page('Validation','04 &nbsp; / &nbsp; Individual robot risk','Where the screen still fails',f"""
<p class="lead">The table counts each chassis once per class across all admitted masses.</p>
{risks()}
<p class="small">¹ Among robots given a positive limit, the percentage reaching at least one physical stop at or below that limit. The 1% development target was exceeded in the reduced weak-motor group for both load classes. This target was used to choose model settings and is not a guaranteed bound.</p>
<div class="box risk"><b>Counting each robot once.</b> Of those with a positive estimate, 23 of 1,420 reduced designs and 4 of 47 Gazebo designs hit a stop on an admitted start. At the exact proposed limits in extra runs, 41 of 1,420 and 8 of 47 hit a stop.</div>
<h3>What was learned from calibration?</h3>
<p>Each guarded 10 s fit started with an unloaded 3–5° lean. A candidate then underwent independent 6 s releases near +3.5° and −3.5°. The observer measured forward travel, pitch and yaw response, wheel speed, drive effort, saturation and estimated reserve. It combined both directions into 16 integer features including effective pitch length.</p>
<p>An offline random forest used 1,448 training chassis and 490 separate tuning chassis, all from the development simulator. Sixteen trees with depth at most five score failures at each mass. Each physical stop receives full loss, other failures receive 0.30 and passes receive zero. A higher step inherits failure at any lower step. Offset or moving limits cannot exceed the centered limit.</p>
<h3>Physics and pass criteria</h3>
<p>Both engines used 1 ms physics, 200 Hz feedback, traction limits, drivetrain delay, backlash, voltage sag, deadband, slip and quantized, noisy sensors. Normalized nominal drive force was 0.36–1.30 times bare body weight in the standard draws and 0.36–0.52 in weak draws. The two ranges overlap.</p>
<p class="small">A physical stop means pitch error or roll exceeded 35° or travel exceeded 3 m. A pass also required 10 s completion, travel within 0.75 m, and final-second RMS error within 2°, 0.06 m/s and 0.10 m. Fixed centered cargo sat at 0.55 or 1.85 times bare center height. Offset and sliding cargo sat at 1.18 times that height with a 0.14–0.30 height displacement.</p>
<h3>Would an extra margin prevent stops?</h3>
<p>As a follow-up, we subtracted 20 percentage points from each estimate and rescored the same sweep. This kept 8,642 starts with 4 stops in the reduced model and 300 starts with 3 stops in Gazebo. A flat margin still left failures. The firmware uses the original estimates.</p>
""")
neval=sum(int(accounts[k]['total']) for k in groups)
nextra=sum(int(T[k,'both']['starts']) for k in groups)
page('Arduino Uno','05 &nbsp; / &nbsp; Implementation','From calibration to a load check',f"""
<p class="lead">The separate capacity sketch accepts the four-byte length candidate, measures both unloaded releases and returns that length plus two percentage bytes. Estimation runs after the motors are disarmed.</p>
{table(['Uno build','Flash, B','Static RAM, B','Flash left, B'],[['Original serial calibration','31,336','673','920'],['Capacity serial bench','22,982','261','9,274'],['Gated deployment harness','20,698','184','11,558']],'',[1])}
<p class="small">Separate 16 MHz ATmega328P binaries, Arduino AVR Boards 1.8.8, avr-g++ 7.3. Static RAM excludes stack. The forest occupies 5,232 bytes of flash tables. Neither serial example drives a motor. Drivers, IMU fusion, watchdog and application code are additional.</p>
<h3>Bench verification</h3>
<p>Across 14,400 emulated capacity updates on six simulated chassis, every output and all six profile bytes per chassis matched the desktop implementation. Median time was 0.930 ms and the maximum observed was 2.354 ms in a 5 ms period, including the final export in the probe. Observed stack reached 425 bytes. This does not guarantee a deadline on hardware.</p>
<p>A separate UART emulation replayed an entire two-release session, read back the capacity and tested a bad profile, wrong lean direction and timeout. The staged host implementation matched all 1,536 reduced-model qualification decisions and all 1,450 published limits.</p>
<h3>Using the results</h3>
<p><b>1 &nbsp; Measure.</b> Supply empty weight including wheels, battery and normal equipment. A prior length profile can be reused with fresh release checks. The original four bytes alone cannot reconstruct the two limits.</p>
<p><b>2 &nbsp; Screen.</b> Select the known class and provide a measured or upper-bound payload weight. Reject unknown layouts, adverse conditions, invalid records and requests over the limit. Keep mechanical and thermal ratings independent.</p>
<p><b>3 &nbsp; Verify.</b> Use a catch fixture, disarm between releases and approach any proposed limit gradually with the final battery, software and mounting geometry. Never treat a successful estimate as permission for unattended operation.</p>
<div class="box"><b>Study scope.</b> {num(neval)} fresh evaluation trajectories and {num(nextra)} additional repeat starts. The development set used {num(accounts['learn']['total'])} trajectories. Repeated trials are correlated. No physical robot was tested. The ZIP contains raw outcomes, paired decisions, code, profiles and reproduction instructions.</div>
""")
doc='<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Payload capacity after calibration</title><style>'+css+'</style></head><body>'+''.join(pages)+'</body></html>'
Path('capacity.html').write_text(doc)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path=which('chromium'),args=['--no-sandbox'])
    docview=browser.new_page();docview.set_content(doc);docview.emulate_media(media='print')
    margins=docview.evaluate("""()=>Array.from(document.querySelectorAll("section"),e=>Math.round((e.querySelector("footer").getBoundingClientRect().top-e.querySelector("main").getBoundingClientRect().bottom)/3.78))""")
    overflow=docview.evaluate("""()=>Array.from(document.querySelectorAll("table")).filter(x=>x.clientWidth>x.parentElement.clientWidth+2).length""")
    print('Content margins in mm',margins,'Overflow',overflow)
    if '--preview' not in sys.argv:assert min(margins)>=2 and not overflow
    docview.pdf(path='capacity.pdf',prefer_css_page_size=True,print_background=True,tagged=True,outline=True)
    browser.close()
