"""Build the web and print versions from audited CSV tables."""
from analyze import R, read, methods
from pathlib import Path
from playwright.sync_api import sync_playwright
from shutil import which
import sys
def data(filename):return read(R/(filename+'.csv'))
S={(r['panel'],r['method']):r for r in data('summary')}
D={(r['panel'],r['contrast'].split()[-1],r['metric']):r for r in data('paired')}
C={(r['panel'],r['method'],r['condition']):r for r in data('conditions')}
H={r['build']:r for r in data('hardware')}
T=data('trace')
if '--preview' not in sys.argv:assert len(S)==21
panels=[g for g in ('fresh','weak','gzweak') if (g,'single') in S]
labels=dict(fresh='Standard · reduced',weak='Weak · reduced',gzweak='Weak · Gazebo',reduced='Original · reduced',gazebo='Original · Gazebo',fault='Reduced',gzfault='Gazebo')
names=dict(legacy='Original',single='Guarded',four='Four values')
def num(x):return f'{int(x):,}'
def perc(x):return f'{float(x):.2f}%'
def ci(g,m='legacy',k='deployed_passes'):
    d=D[g,m,k]
    return f"{float(d['change_pp']):+.2f} &nbsp; [{float(d['low_pp']):+.2f}, {float(d['high_pp']):+.2f}]".replace('-','−')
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
#p3 .tight td,#p3 .tight th{font-size:9.25pt;padding:1.23mm 1.55mm}
#p2 .legend{font-size:9.4pt;color:#476173}
"""
pages=[]
def page(tag,label,title,content):
    n=len(pages)+1
    h='h1' if n==1 else 'h2'
    pages.append(f'''<section id="p{n}"><header><b>TWO-WHEEL BALANCE &nbsp; / &nbsp; CALIBRATION SAFETY</b><span>{tag.upper()}</span></header><main><div class="label">{label}</div><{h}>{title}</{h}>{content}</main><footer><span>UNO &nbsp; / &nbsp; 200 HZ &nbsp; / &nbsp; SIMULATION STUDY</span><b>26 DEC 2026 &nbsp; &nbsp; {n:02d} / 05</b></footer></section>''')
def mainrows(gs):
    rows=[]
    for g in gs:
        for m in methods:
            s=S[g,m]
            rows.append([labels[g] if m=='legacy' else '',names[m],num(s['physical_stops']),num(s['qualified'])+' / '+num(s['n']),num(s['deployed_passes'])+' / '+num(s['scheduled']),perc(s['scheduled_pct'])])
    return table(['Panel','Fit','Stops','Qualified','Passed','Rate'],rows,'tight',range(1,len(rows),3))
def plot(g,end,trigger,caption):
    # Show both traces without extending the failed run.
    width=650;left=42;right=638;top=21;bottom=162
    X=lambda t:left+(right-left)*float(t)/end
    Y=lambda p:top+(bottom-top)*(18-float(p))/55
    text='<svg viewBox="0 0 650 189" role="img" aria-label="'+caption+'">'
    for v in [15,0,-15,-30]:
        text+=f'<path d="M{left} {Y(v):.1f}H{right}" stroke="{("#adbec8" if v==0 else "#d7e1e7")}"/><text text-anchor="end" x="34" y="{Y(v)+4:.1f}">{v}°</text>'
    for i in range(6):
        t=i*end/5
        text+=f'<text x="{X(t):.1f}" y="182" text-anchor="middle">{t:.2f}</text>'
    fixture=[t for t in T if t['panel']==g]
    for m,color in [('legacy','#ba5c25'),('single','#006e64')]:
        z=[t for t in fixture if t['method']==m and float(t['seconds'])<=end]
        coords=' '.join(f"{X(t['seconds']):.2f},{Y(t['true_pitch_deg']):.2f}" for t in z)
        text+=f'<polyline points="{coords}" stroke="{color}" stroke-width="2.5" fill="none"/>'
    event=next(t for t in fixture if t['method']=='single' and t[trigger]=='1')
    x=X(event['seconds'])
    text+=f'<path d="M{x:.2f} {top}V{bottom}" stroke="#42637b" stroke-dasharray="4 3"/><circle cx="{x:.2f}" cy="{Y(event["true_pitch_deg"]):.2f}" r="3.7" fill="#006e64"/><text x="{x+6:.2f}" y="17">{caption}</text>'
    text+='<text x="590" y="17">seconds</text>'
    return text+'</svg>'
trials=sum(int(v['trajectories']) for v in data('accounting') if v['source']=='rerun')
page('Results','01 &nbsp; / &nbsp; Unloaded, supported starts','Weak motors during calibration',f"""
<p class="lead">In the fresh reduced-model tests, a change in pitch feedback prevented all 101 original fitting stops. On fresh weak-drive Gazebo robots the count fell from five to one, with a new failure on a different chassis.</p>
<div class="cards"><div><b>71 → 0</b>Fitting stops on 512 fresh weak-drive designs</div><div><b>+72</b>Additional weak designs approved after both release checks</div><div><b>4 bytes</b>One fitted effective length retained after reset</div></div>
<h3>Results on previously unseen designs</h3>
{mainrows(panels)}
<p class="small">Stops are simulated physical limits during the initial fit. Each qualified robot gets seven changed-condition starts. The rate counts passes across all scheduled starts, including zero credit for every unapproved robot. The original and guarded fits each export one value. The third row in each group uses the existing four-parameter model.</p>
<h3>What changed in deployment success?</h3>
{table(['Guarded minus comparator','Original, pp [95%]','Four values, pp [95%]'],[[labels[g],ci(g),ci(g,'four')] for g in panels])}
<p class="small">Percentage points (pp) with descriptive percentile intervals from 10,000 paired resamples of whole designs. Repeated starts stay together. No multiplicity correction or predefined equivalence margin. Each simulator uses a separate set of robots.</p>
<div class="box risk"><b>Safety boundary.</b> Unloaded qualification does not establish safe payload handling. Among 72 newly qualified weak-drive robots, 142 of 504 changed-condition starts reached a physical stop. A fixture and an independent cutoff are essential.</div>
""")
page('Mechanism','02 &nbsp; / &nbsp; Measured motion','When the controller intervenes',f"""
<p class="lead">The controller watches forward travel and the effective pitch length it already estimates. It requires no mass, torque rating or additional sensor.</p>
<h3>1 &nbsp; Change feedback before a large reversal</h3>
<p>When absolute odometry exceeds 0.120 m and the estimated effective length exceeds 0.28 m, the fit switches once to a fixed weak-drive setting. This increases pitch damping, reduces relative position weighting and cancels remaining identification pulses. The setting goes from 120 to 8 and is discarded after fitting.</p>
<div class="legend"><b style="color:#006e64">━ Guarded</b> &nbsp;&nbsp; <b style="color:#ba5c25">━ Original</b> &nbsp;&nbsp; True pitch relative to upright, reduced model</div>
{plot('fresh',2.5,'switched','Feedback switch at 0.415 s')}
<p class="small">Fresh design 72. The original controller reached the 35° limit at 1.99 s. The guarded fit completed, qualified and retained a single value. Only the first 2.5 seconds are shown.</p>
<h3>2 &nbsp; Latch failure when motion exceeds the limits</h3>
<p>A measured pitch magnitude of 0.19 rad (10.9°) or travel of 0.45 m ends fitting. The controller requests zero on both wheels and prevents profile publication and rearming. A fresh attempt requires a new session.</p>
{plot('fault',.75,'tripped','Zero request at 0.440 s')}
<p class="small">Underpowered design 0. The traces overlap until cutoff. The guarded robot reaches the physical limit at 0.700 s. Neither motor commands nor software can catch a falling chassis after power is removed. Both examples are the first matching design IDs in their panels. The guard reads sensors, while the curves use simulator ground truth.</p>
<div class="box risk"><b>One new failure in Gazebo.</b> The five original weak-drive fitting stops cleared. Design 11 switched at 0.39 s, cut its requests at 6.81 s and reached 35° at 7.10 s. With the same chassis and tilt but 28 new combinations of sensor noise and initial gear position, the guarded fit stopped 8 times, the original twice and the four-value fit 4 times. This exploratory check is excluded from the primary results.</div>
""")
def scenario():
    return table(['Deployment','Original','Guarded','Four values','Guarded stops'],
        [[n]+[C['weak',m,n]['success'] for m in methods]+[C['weak','single',n]['stops']]
        for n in ('Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress')])
def breakdown():
    rows=[]
    for g in panels:
        for m in methods:
            s=S[g,m]
            rows.append([labels[g] if m=='legacy' else '',names[m],num(s['candidate']),num(s['restart'])+' / '+num(s['qualified']),perc(s['qualified_pct']),num(s['deployment_stops']),num(s['all_seven'])])
    return table(['Panel','Fit','Fitted','Restart','Pass rate¹','Stops¹','All 7²'],rows,'tight',range(1,len(rows),3))
page('Deployment','03 &nbsp; / &nbsp; Coverage and risk','What happens after a restart?',f"""
<p class="lead">Most gains came from qualifying more robots. On the 419 weak reduced-model robots approved by both single-value procedures, the guarded controller passed 2,571 of 2,933 starts and the original passed 2,573.</p>
{breakdown()}
<p class="small">¹ Changed-condition pass rate and physical stops among tested starts on qualified robots. The restart column measures the original unloaded configuration after clearing state. &nbsp;² Designs passing every changed condition. One of the 47 qualified weak Gazebo robots hit a physical stop on its guarded restart.</p>
<h3>Which loads challenged the weak motors?</h3>
<p>Each condition had 512 scheduled reduced-model starts. The first three columns count successful starts. The fourth records physical stops among the 491 robots qualified by guarded fitting.</p>
{scenario()}
<p>Combined stress adds low traction, 32% less torque, 17% less free speed, additional drive delay and a push while carrying moving cargo. It accounted for 292 of 473 deployment stops after guarded calibration.</p>
<div class="box"><b>Using the recovery flag.</b> The new procedure qualified 72 additional weak-drive robots. They passed 343 of 504 changed-condition starts. If <code>recoveryUsed()</code> is true, record that separately and require supervised load tests. Releasing a profile should never authorize an untested payload.</div>
""")
def overload():
    return table(['Simulator','Designs','Original','Guarded','Four values','Trips¹','Lead²'],[
        [labels[g],S[g,'single']['n']]+[S[g,m]['physical_stops'] for m in methods]+[S[g,'single']['trips'],S[g,'single']['lead_median_ms']+' ms'] for g in ('fault','gzfault')])
def signals():
    return table(['Guarded fit','Switches','Cutoffs','Physical stops','95th pct. pitch'],[[labels[g]]+[S[g,'single'][k] for k in ['switches','trips','physical_stops']]+[f"{float(S[g,'single']['peak_p95_deg']):.2f}°"] for g in panels])
page('Safety limits','04 &nbsp; / &nbsp; Failure accounting','A cutoff cannot hold up the robot',f"""
<p class="lead">The simulation keeps moving after the zero request. It retains actuator delay and motor dynamics, and assumes no human or fixture intervenes. All observed falls count, including those following a cutoff.</p>
<h3>Guard activity in fresh, in-range tests</h3>
{signals()}
<p class="small">The last column gives the 95th percentile of each design’s peak absolute physical pitch during fitting. Switching changes the feedback settings once per attempt. An actual cutoff disables publication.</p>
<h3>Deliberately underpowered robots</h3>
<p>These additional designs had a nominal drive force of just 5–20% of bare body weight. Each controller attempted a single unloaded fit. No profile from these trials was approved or deployed.</p>
{overload()}
<p class="small">The three controller columns count physical stops. ¹ Guarded software cutoffs. ² Median time from the guarded cutoff to the physical stop. The minimum observed lead was 115 ms in the reduced model and 125 ms in Gazebo. A human response within these times cannot be assumed.</p>
<div class="box risk"><b>Practical limit.</b> The four-value procedure reached fewer stops in this extreme test. The guarded fit uses a fixed rescue setting and cannot compensate for arbitrary loss of actuator authority. A mechanical catch, independent motor disable and current limit remain necessary.</div>
<h3>Regression on the previous designs</h3>
{mainrows(['reduced','gazebo'])}
<p class="small">The guarded controller was rerun. Original and four-value outcomes are from the previous study. A repeat of the original 1,024 reduced fits reproduced its outcome file after normalizing the method ID. These groups informed development.</p>
""")
def hardware():
    rows=[]
    for key,title in [('single','Deployment'),('onefit','Fit only'),('commission1','Full session'),('exampleCommission','Serial calibration'),('exampleBalance','Serial deployment')]:
        h=H[key]
        rows.append([title,num(h['flash']),num(h['static_sram']),num(h['samples']) if h['samples'] else '—',*[f"{float(h[k])/1000:.3f}" if h[k] else '—' for k in ('medianUs','maxUs')]])
    return table(['Build','Flash, B','Static RAM, B','Updates','Median, ms','Max, ms'],rows,'tight',[2])
page('Arduino Uno','05 &nbsp; / &nbsp; Implementation and reproducibility','A 5 ms control period on an Uno',f"""
<p class="lead">The full-session harness used 28,930 flash bytes and 715 static SRAM bytes. Its longest observed update left 0.91 ms for other work. The deployment controller and four-byte profile format are unchanged.</p>
{hardware()}
<p class="small">Arduino AVR Boards 1.8.8 with avr-g++ 7.3, ATmega328P at 16 MHz. Flash limit 32,256 B. SRAM limit 2,048 B. Static RAM excludes stack. Session stack reached 717 B in the separate instruction probe. Observed maxima cannot guarantee a deadline after adding drivers or interrupts.</p>
<h3>What was verified</h3>
<p>AVR instruction replay matched every wheel output on 60,192 updates, including three complete recovery sessions and four injected trips. An additional emulation of the serial sketch checked the recovery flag, timeout, latching, all 4,400 stage updates and the exact exported bytes. These examples have no motor outputs. On the host, the staged firmware reproduced all 2,560 reduced-model decisions and every approved profile byte.</p>
<h3>How the simulations were run</h3>
<p>Each panel paired the procedures by chassis, disturbances and sensor seeds. The 200 Hz feedback loop received fused pitch, pitch rate, wheel speed and distance, yaw rate and encoder yaw. Both engines used 1 ms physics, friction, backlash, delayed drive, deadband, voltage sag, slip, noise and encoder quantization. Gazebo Harmonic used DART with ROS 2 Jazzy in-process messaging.</p>
<p>After a 10 s unloaded fit from 3–5°, each candidate faced fresh 6 s releases at ±3.5°. The new feedback setting was discarded on reset. Only the effective pitch length was retained by the single-value methods. Both continued adapting drive response in RAM. Qualification required both directions to settle. Each deployment began with cleared state.</p>
<p>A physical stop meant pitch error or roll over 35° or displacement over 3 m. To pass, a 10 s deployment stayed within 0.75 m with final-second RMS pitch error ≤2°, speed ≤0.06 m/s and displacement ≤0.10 m. Unapproved robots receive zero credit. Their missed starts are excluded from the fall count.</p>
<p class="small">The analysis covers {num(trials)} new trajectories in the primary, regression and underpower runs, including diagnostic tests of rejected profiles. Development used two separate 192-design groups. Normal drive force was 36–130% of bare body weight, restricted to 36–52% in the weak groups. New designs come from the same modeled family. No physical robot was tested.</p>
<div class="box"><b>Integration.</b> After the serial bench sequence, command <code>R</code> returns the recovery flag and stage. Command <code>P</code> returns four bytes plus the stage only after successful qualification. The adapter must handle motor polarity, current limits, sensor fusion, watchdog and emergency disarm.</div>
""")
doc='<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Weak motors during calibration</title><style>'+css+'</style></head><body>'+''.join(pages)+'</body></html>'
Path('safety.html').write_text(doc)
with sync_playwright() as p:
    browser=p.chromium.launch(executable_path=which('chromium'),args=['--no-sandbox'])
    docview=browser.new_page();docview.set_content(doc);docview.emulate_media(media='print')
    margins=docview.evaluate("""()=>Array.from(document.querySelectorAll("section"),e=>Math.round((e.querySelector("footer").getBoundingClientRect().top-e.querySelector("main").getBoundingClientRect().bottom)/3.78))""")
    overflow=docview.evaluate("""()=>Array.from(document.querySelectorAll("table")).filter(x=>x.clientWidth>x.parentElement.clientWidth+2).length""")
    print('Content margins in mm',margins,'Overflow',overflow)
    if '--preview' not in sys.argv:assert min(margins)>=2 and not overflow
    docview.pdf(path='safety.pdf',prefer_css_page_size=True,print_background=True,tagged=True,outline=True)
    browser.close()
