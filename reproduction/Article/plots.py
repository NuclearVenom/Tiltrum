"""Source plots for the article. Inputs use the archived paired metrics and ordered braking measurements."""
import csv,sys,os
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
from matplotlib.lines import Line2D
plt.rcParams.update({'font.size':9,'font.family':'DejaVu Sans','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#8a989e','axes.linewidth':0.6,'xtick.color':'#293942','ytick.color':'#293942','text.color':'#13252f','axes.labelcolor':'#192c36','xtick.major.size':2,'ytick.major.size':0})
def save(f,n):
    f.savefig(n+'.png',dpi=360,facecolor='white')
    im=Image.open(n+'.png').convert('RGB').quantize(96,method=0,dither=0); im.save(n+'.png',optimize=True,dpi=(360,360))
    plt.close(f)
a='#006b67';b='#89411b'
rows=list(csv.DictReader(open('evidence/locomotion-v06/paired.csv')))
fig,ax=plt.subplots(figsize=(6.7,2.58))
fig.subplots_adjust(left=.229,right=.963,top=.82,bottom=.207)
labels=['All tasks','Brake','Sliding load','Square step','Fixed offset','High load','Low load','Empty']
keys=['All','Brake','Sliding','Threshold','Offset','High','Low','Empty']
ax.set_ylim(-.52,7.55);ax.set_xlim(-12,56)
ax.axvline(0,lw=.85,color='#384456')
ax.grid(axis='x',color='#ccd4d7',linewidth=.45,zorder=0)
ax.set_yticks(range(8),labels[::-1]);ax.tick_params(axis='y',pad=7)
ax.set_xlabel('Change in full passes (percentage points)',labelpad=4)
for engine,color,marker,dy,title in [('test',a,'o',.15,'Reduced model'),('gztest',b,'s',-.15,'Gazebo')]:
    vals=[next(r for r in rows if r['group']==engine and r['comparison']=='primary' and r['scope']==key) for key in keys]
    d,l,h=[np.array([float(r[k]) for r in vals]) for k in ['delta_pp','low_pp','high_pp']]
    ax.errorbar(d, np.arange(7,-1,-1)+dy, xerr=[d-l,h-d], fmt=marker,mec=color,mfc=color if marker=='o' else 'white',capsize=2.4,ms=4.2,color=color,lw=1.15,zorder=3,label=title)
ax.legend(frameon=False,ncol=2,loc='lower center',bbox_to_anchor=(.45,1.015),borderaxespad=.08)
save(fig,'effects')
if len(sys.argv)>1:
    with open('braking.csv','w') as f:
        w=csv.writer(f);w.writerow(['engine','id','time_old','time_new','overrun_old','overrun_new'])
        for g in ['test','gztest']:
            def dat(arm):return list(csv.DictReader(open(Path(sys.argv[1])/'results'/f'{g}_{arm}_motion.csv')))
            for o,n in zip(dat('old'),dat('new')):
                assert o['id']==n['id']
                if int(n['id'])%12!=2 or o['completed']!='1' or n['completed']!='1':continue
                w.writerow([g,o['id'],o['brake_time'],n['brake_time'],o['brake_m'],n['brake_m']])
allbr=list(csv.DictReader(open('braking.csv')))
fig,axes=plt.subplots(1,2,figsize=(6.7,2.67),sharey=True)
fig.subplots_adjust(left=.116,right=.974,bottom=.208,top=.768,wspace=.13)
for j,(ax,g,title,n) in enumerate(zip(axes,['test','gztest'],['Reduced model','Gazebo'],[1459,94])):
    sub=[r for r in allbr if r['engine']==g]
    assert len(sub)==n
    for version,c,ls,name in [('old','#485979','--','0.5.0'),('new',a,'-','0.6.0')]:
        times=sorted(float(r['time_'+version]) for r in sub)
        ax.step([0]+times+[100],np.r_[0,np.arange(1,n+1)*100/n,100],where='post',color=c,lw=1.6,ls=ls,label=name)
    ax.set_ylim(0,103);ax.set_xlim(0,3.5);ax.set_xticks([0,1,1.8,2.5,3.5],['0','1','1.8','2.5','3.5'])
    ax.set_title(title+'  (n = '+format(n,',')+')',fontsize=9.4,fontweight='bold',pad=6)
    ax.set_yticks([0,25,50,75,100]);ax.grid(axis='y',color='#cad4d8',lw=.55)
    ax.axvline(1.8,color=b,lw=1.15,linestyle=':',label='Time limit')
axes[0].set_ylabel('Reached dwell (%)')
fig.text(.534,.032,'Time from brake command to start of dwell (s)',ha='center')
fig.legend(*axes[0].get_legend_handles_labels(),ncol=3,frameon=False,loc='upper center',bbox_to_anchor=(.53,1.03))
save(fig,'braking')

data=list(csv.DictReader(open('deadline_sensitivity.csv')))
fig,ax=plt.subplots(figsize=(6.7,2.54))
fig.subplots_adjust(left=.116,right=.965,bottom=.23,top=.815)
ax.set_axisbelow(True)
ax.axvspan(1.66,2.34,color='#e5f2f1')
ax.grid(axis='y',color='#c6d3da',lw=.55)
for panel,color,marker,off,label in [('test',a,'o',-.087,'Reduced model'),('gztest',b,'s',.087,'Gazebo')]:
    pts=[row for row in data if row['panel']==panel]
    y,l,h=[np.asarray([float(row[key]) for row in pts]) for key in ['delta_pp','lo','hi']]
    ax.errorbar(np.arange(6)+off,y,np.array([y-l,h-y]),color=color,markersize=4,fmt=marker,linestyle='none',capsize=3,lw=1.1,label=label)
ax.set_xticks(range(6),['1.2 s','1.5 s','1.8 s','2.1 s','2.4 s','Omitted'])
ax.set_ylim(-2,64);ax.set_yticks([0,15,30,45,60])
ax.set_xlabel('Dwell deadline (original rule shaded)');ax.set_ylabel('Pass gain (points)')
ax.legend(ncol=2,loc='upper center',bbox_to_anchor=(.5,1.27),frameon=False)
save(fig,'sensitivity')
