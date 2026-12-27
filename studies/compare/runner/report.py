"""Produce the standalone comparison and its matching print report."""
import csv,json
from pathlib import Path
from html import escape
from distribution import SCENARIOS
from playwright.sync_api import sync_playwright
from shutil import which
def read(k):
    with open('results/'+k+'.csv') as f:return list(csv.DictReader(f))
groups=['reduced','gazebo']
titles=dict(reduced='Reduced model',gazebo='ROS 2 + Gazebo')
names=dict(single='One parameter',four='Four parameters',pid='Tuned PID',lqr='LQR',rls='RLS self-tuner')
modes=list(names)
def lookup(k):return {g:{r['method']:r for r in read(g+'_'+k)} for g in groups}
S=lookup('summary'); F=lookup('fit_summary')
D={g:{(row['other'],row['cohort'],row['endpoint']):row for row in read(g+'_differences')} for g in groups}
SCE={g:{(r['method'],r['scenario']):r for r in read(g+'_scenarios')} for g in groups}
H={r['build']:r for r in read('hardware')}
A={g:json.load(open('results/'+g+'_audit.json')) for g in groups}
def pc(a,b):return f'{int(a)/int(b)*100:.2f}%'
def fmt(n):return f'{int(n):,}'
def ratio(a,b):return f'{fmt(a)} / {fmt(b)}'
def sign(n):return f'{float(n):+.2f}'.replace('-','−')
def ci(d):return f"{sign(d['delta_pp'])} &nbsp; [{sign(d['low_pp'])}, {sign(d['high_pp'])}]"
def contrast(g,k='all',m='four',outcome='deploy'):return D[g][m,k,outcome]
def tbl(labels,rows,css='',highlight=()):
    return '<table class="'+css+'"><thead><tr>'+''.join('<th>'+i+'</th>' for i in labels.split('|'))+'</tr></thead><tbody>'+''.join('<tr class="'+('focus' if i in highlight else '')+'">'+''.join(f'<td>{s}</td>' for s in rr)+'</tr>' for i,rr in enumerate(rows))+'</tbody></table>'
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
#p3 .tight td,#p3 .tight th{padding:1.03mm 1.85mm}
#p5 .tight td,#p5 .tight th{padding:1.21mm 1.85mm}
#p4 .bars div{margin:1.45mm 0}
"""
pages=[]
def page(tag,label,title,content):
    n=len(pages)+1
    h='h1' if n==1 else 'h2'
    pages.append(f'''<section id="p{n}"><header><b>TWO-WHEEL BALANCE &nbsp; / &nbsp; EXPERIMENT {n:02d}</b><span>{tag.upper()}</span></header><main><div class="label">{label}</div><{h}>{title}</{h}>{content}</main><footer><span>UNO &nbsp; / &nbsp; 200 HZ &nbsp; / &nbsp; HELD-OUT SIMULATION STUDY</span><b>26 DEC 2026 &nbsp; &nbsp; {n:02d} / 05</b></footer></section>''')
def bars():
    html='<div class="bars"><div><b>Controller</b><b class="barhead">Reduced &nbsp; / &nbsp; 7,168 starts</b><b class="barhead">Gazebo &nbsp; / &nbsp; 336 starts</b></div>'
    for i in modes:
        html+='<div><span>'+names[i]+'</span>'
        for g in groups:
            value=float(S[g][i]['scheduled_pct'])
            html+=f'<span class="bar {"blue" if g=="gazebo" else ""}"><i style="width:{value}%"></i><b>{value:.2f}%</b></span>'
        html+='</div>'
    return html+'</div>'
def arow(m):
    row=[names[m]]
    for g in groups:
        v=S[g][m];row.extend([ratio(v['passes'],v['scheduled']),ratio(v['all_seven'],v['assigned'])])
    return row
page('Decision brief','01   /   Five controllers on 1,072 new robots','Can one learned value replace four?',f"""
<p class="lead">In matched tests, a robot that retained only its fitted pitch length balanced about as often as one that retained all four coefficients. The four-parameter workflow qualified more robots in both simulators.</p>
<div class="cards"><div><b>4 bytes</b>One fitted length crosses the controller reset, down from 16 bytes</div><div><b>1 pass</b>Difference across 6,202 reduced-model tests on jointly approved robots</div><div><b>0.964 ms</b>Largest observed single-profile update on an emulated 16 MHz AVR</div></div>
<h3>Success across all scheduled starts</h3>
{bars()}
<p class="small">Each bar spans 0 to 100%. For every design, all seven deployment conditions count. A missing or rejected profile earns no credit. The three reference controllers run on every design without a release gate.</p>
{tbl('Controller|Reduced passes|All seven¹|Gazebo passes|All seven¹',[arow(m) for m in modes],'tight',(0,1))}
<p class="small">¹ Designs passing every changed condition, including the combined stress case. The two populations are separate draws. No real robots were used.</p>
<div class="box"><b>Recommendation.</b> Keep the four-parameter procedure as the default for unfamiliar hardware. The 12-byte saving in the profile has little effect on runtime memory or speed. Both versions use the same Lite feedback loop.</div>
<div class="box risk"><b>Commissioning risk.</b> The single-value fit triggered 22 simulated stops on the reduced panel and one in Gazebo. The four-value fit triggered none in either panel. A fixture and independent hardware cutoff remain essential.</div>
<p class="small"><a href="#p2">Qualification and causes</a> &nbsp; / &nbsp; <a href="#p3">Matched results</a> &nbsp; / &nbsp; <a href="#p4">Arduino sizing</a> &nbsp; / &nbsp; <a href="#p5">Methods and limitations</a></p>""")
def stage(g,m):
    s=S[g][m];f=F[g][m]
    return [names[m],s['fitted'],f['stop'],f['failed_release'],s['eligible'],ratio(s['restart'],s['eligible']),pc(s['passes'],s['tested'])]
def flow(g):
    return tbl('Calibration|Fits|Stops|Rejected¹|Approved|Restart|Changed²',[stage(g,m) for m in modes[:2]],'tight',(0,))
def both(g):
    a=A[g];return [titles[g],a['both_qualified'],a['single_only_qualified'],a['four_only_qualified'],a['neither_qualified']]
page('Qualification','02   /   Accounting for selection','Where the workflows diverged',f"""
<p class="lead">The single-value procedure learned length directly. It never fitted drive response, yaw gain or motor mismatch in the calibration stage. The familiar four-parameter controller and the new controller both had to pass the same release checks.</p>
<h3>Reduced model &nbsp; / &nbsp; 1,024 designs</h3>
{flow('reduced')}
<h3>ROS 2 Jazzy and Gazebo Harmonic &nbsp; / &nbsp; 48 designs</h3>
{flow('gazebo')}
<p class="small">Fits are valid candidates. Stops count physical stop events during the calibration rollout. ¹ Candidates rejected by one or both directional releases. ² Seven-condition pass rate among each method’s own approved robots. Some completed calibrations fail settling or estimate checks.</p>
<h3>Which robots passed both procedures?</h3>
{tbl('Population|Both|Single only|Four only|Neither',[both(g) for g in groups])}
<p>On the reduced panel the single procedure produced three more candidates, then lost 29 to release checks compared with ten for the original procedure. Of the 70 extra deployment passes for four parameters, 69 came from differing sets of approved robots. The remaining difference was one pass among robots approved by both.</p>
<p>On the 44 jointly approved Gazebo robots, the single version passed 291 changed starts and the four-value version passed 286. The latter also qualified three additional designs, adding 16 successes. This explains its 11-pass advantage across all 336 scheduled starts.</p>
<div class="box risk"><b>Which robots were at risk?</b> During single-parameter fitting, the 22 reduced-model stops had a median bare center height of 482 mm compared with 191 mm among the other 1,002. Median rated drive force relative to body weight was 0.42 versus 0.84. These descriptive associations cannot identify a single failure cause.</div>
<p class="small">Simulation follows a failed fit for diagnostic scoring up to a physical stop. The staged firmware can disarm earlier. Replaying the two staged firmware paths on all 1,024 reduced designs reproduced every approval decision and every published byte. Simulation does not establish safe behavior on hardware.</p>""")
def matched(g):
    n=A[g]['both_qualified']
    rows=[]
    for m in modes:
        r=S[g][m]
        rows.append([names[m],ratio(r['common_restart'],n),ratio(r['common_pass'],7*n),pc(r['common_pass'],7*n),fmt(r['common_joint'])])
    return tbl('Controller|Restart|Changed starts|Pass rate|Pass + yaw¹',rows,'tight',(0,1))
def contrastrows():
    rows=[]
    for k in ['all','common']:
        for m in (modes[1:] if k=='all' else ['four']):
            rows.append([('All' if k=='all' else 'Jointly approved')+' / '+names[m],*(ci(contrast(g,k,m)) for g in groups)])
    return rows
page('Paired analysis','03   /   Jointly approved cohort','How well did each controller balance?',f"""
<p class="lead">Only designs approved by both procedures enter this comparison. That keeps the robots identical across methods but may select easier designs.</p>
<h3>Reduced model &nbsp; / &nbsp; 886 jointly approved designs</h3>
{matched('reduced')}
<h3>Gazebo &nbsp; / &nbsp; 44 jointly approved designs</h3>
{matched('gazebo')}
<p class="small">¹ Number of changed starts satisfying both the balance criterion and a maximum absolute heading excursion of 10°. Restart is a separate matched-configuration test after a full state reset.</p>
<h3>One parameter minus each alternative</h3>
{tbl('Cohort / comparator|Reduced, pp [95%]|Gazebo, pp [95%]',contrastrows(),'tight',(0,4))}
<p>Positive differences favor one parameter. A one-pass gap can mask disagreements. On jointly approved reduced designs, one parameter alone passed 54 starts and four parameters alone passed 55.</p>
<div class="box"><b>Interpretation.</b> Intervals use 10,000 paired resamples of whole designs (seed 895106), in percentage points (pp). There was no multiplicity adjustment or predefined equivalence margin. A small observed difference cannot establish equivalence.</div>
<p class="small">The three reference controllers are our own implementations. Each starts directly without per-robot fitting. Results depend on these designs, tuning budgets and disturbances.</p>""")
def hw(k,title):
    h=H[k]
    return [title,fmt(h['flash_bytes']),fmt(h['static_ram_bytes']),*[f"{float(h[l])/1000:.3f}" for l in ('medianUs','p99Us','maxUs')]]
page('Arduino Uno','04   /   Embedded implementation','The runtime fits within the measured budget',f"""
<p class="lead">An Arduino Uno provides 32,256 application flash bytes, 2,048 bytes of SRAM and a 5 ms period at 200 Hz. All five controller builds fit. Commissioning is the tightest stage.</p>
<h3>Linked size and separate instruction replay</h3>
{tbl('Build|Flash, B|Static RAM, B|Median, ms|p99, ms|Max, ms',[hw(k,title) for k,title in list(names.items())+[('onefit','Single fit'),('fourfit','Four-value fit'),('commission1','Single session'),('commission4','Four-value session')]],'tight',(0,7))}
<p class="small">A session includes fitting, both supported releases and disarming. Fit-only builds exclude validation. Static RAM is data plus BSS. Stack and ordinary application code are additional. The observed maximum is specific to the replay inputs.</p>
<h3>How much of the 5 ms period was used?</h3>
<div class="bars">"""+''.join(f'''<div style="grid-template-columns:38mm 1fr"><span>{label}</span><span class="bar"><i style="width:{float(H[k]['maxUs'])/50}%"></i><b>{float(H[k]['maxUs'])/50:.1f}%</b></span></div>''' for k,label in [('single','Single runtime'),('four','Four-value runtime'),('commission1','Single session'),('commission4','Four-value session')])+"""</div>
<p>The calibrated runtimes use the same 126-byte controller object. Their small timing difference should not drive a design choice. Both use fixed-point feedback with floating-point inputs. The RLS self-tuner and fixed references use less flash, with RLS showing occasional longer updates during identification.</p>
<h3>What was actually measured</h3>
<p>AVR GCC 7.3 and Arduino AVR Boards 1.8.8 built the linked size harnesses. A separate avr8js 0.21.1 replay used 14 common streams from two development robots, 28,000 updates per runtime, 4,000 per fit and 8,800 per session. All 165,600 updates reproduced host wheel outputs exactly. Fit and session profiles also matched byte for byte.</p>
<div class="box risk"><b>Hardware limit.</b> The heaviest observed single-session tick left 0.928 ms. The separate serial bench sketch used 31,648 flash bytes, leaving 608 bytes. Neither bench nor instruction replay includes an actual IMU, interrupts, motor driver, fusion, safety circuit or user application. Measure those together before enabling motors.</div>
<p class="small">Study builds used −O2 for runtime and fit probes and size-oriented flags for combined sessions. See results/hardware.csv, results/examples.txt and avr/ for exact flags, observed stack and cycle data.</p>""")
def scen(g):
    return tbl('Condition|Single|Four|PID|LQR|RLS',[[s,*(fmt(SCE[g][m,s]['passed']) for m in modes)] for s in SCENARIOS],'tight',(6,))
page('Protocol and conditions','05   /   Simulation design','What counted as a pass?',f"""
<p class="lead">A 10 s run had to stay within 0.75 m and meet final-second RMS thresholds of 2° pitch error, 0.06 m/s speed and 0.10 m displacement. Exceeding 35° pitch error or roll, or 3 m travel, triggered a physical stop.</p>
<h3>Scheduled successes &nbsp; / &nbsp; 1,024 designs per reduced-model condition</h3>
{scen('reduced')}
<h3>Scheduled successes &nbsp; / &nbsp; 48 designs per Gazebo condition</h3>
{scen('gazebo')}
<p class="small">A low or high load denotes its position. Combined stress includes sliding cargo, a push, weak drive, lower traction and extra lag. Both engines use 1 ms physics steps and a 5 ms control period. The 3D runs use DART contacts and ROS 2 in-process transport.</p>
<h3>How the experiment was separated from tuning</h3>
<p>Settings were chosen on 192 development designs. Each reference used the same staged search. The cascaded PID combines a position PID with pitch PD. The LQR uses an offline Riccati solution with integral and actuator states. The self-tuner applies two-coefficient recursive least squares (RLS) to pitch dynamics and adjusts feedback. All receive the same sensor channels and normalized command limits.</p>
<p>After freezing the code and gains, separate seeds generated 1,024 reduced-model and 48 Gazebo designs. Each fit lasted 10 s. A candidate required fresh 6 s releases from approximately +3.5° and −3.5°. The single profile retains only the effective length. On every restart, Lite relearns drive response from a nominal start. Yaw response and mismatch stay fixed.</p>
<p class="small">There were {fmt(A['reduced']['trajectories'])} reduced and {fmt(A['gazebo']['trajectories'])} Gazebo trajectories, including calibration and diagnostics. The unit of generalization is a chassis. These are new draws from the same simulated family. The source package contains the inputs, trial outcomes, hardware measurements and exact scoring code.</p>""")
data='<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Can one learned value replace four?</title><style>'+css+'</style></head><body>'+''.join(pages)+'</body></html>'
Path('comparison.html').write_text(data)
with sync_playwright() as p:
    b=p.chromium.launch(executable_path=which('chromium'),args=['--no-sandbox','--disable-dev-shm-usage'])
    page=b.new_page();page.set_content(data);page.emulate_media(media='print')
    margins=page.evaluate("""()=>Array.from(document.querySelectorAll("section"),e=>Math.round((e.querySelector("footer").getBoundingClientRect().top-e.querySelector("main").getBoundingClientRect().bottom)/3.78))""")
    print('Content margins (mm)',margins)
    print('Overflow',page.evaluate("""()=>Array.from(document.querySelectorAll("table")).filter(x=>x.clientWidth>x.parentElement.clientWidth+2).length"""))
    page.pdf(path='comparison.pdf',prefer_css_page_size=True,print_background=True,tagged=True,outline=True)
    b.close()
