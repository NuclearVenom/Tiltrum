from validate import *
from replay import play
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter

navy='#153047'; slate='#49677c'; grid='#dce5ea'; sea='#006e64'; orange='#b04d27'
plt.rcParams.update({'font.size':11,'text.color':navy,'axes.labelcolor':navy,'axes.spines.top':False,
    'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':grid,'xtick.color':slate,
    'ytick.color':navy,'xtick.major.size':0,'ytick.major.size':0,'axes.axisbelow':True})
fig,ax=plt.subplots(figsize=(11.2,6.8))
fig.subplots_adjust(left=.205,right=.845,bottom=.18,top=.739)
fig.text(.05,.91,'Learning during balancing improved recovery in all seven tests',fontsize=18,weight='bold')
fig.text(.05,.855,'512 unseen robot designs  /  10 seconds per trial  /  identical starting conditions for both controllers',color=slate)
tab=read('by_condition').set_index('scenario')
left=tab[STATIC]/512; right=tab[LEARNING]/512
ys=np.arange(len(tab))
ax.hlines(ys,left,right,lw=3,color='#c7d6dd')
ax.scatter(left,ys,s=50,facecolor='white',edgecolor=orange,linewidth=2,label='Estimates fixed at startup',zorder=3)
ax.scatter(right,ys,s=68,c=sea,marker='D',label='Updated while balancing',zorder=4)
for y,l,r in zip(ys,left,right):
    ax.text(l-.012,y,f'{l:.1%}',color=orange,va='center',ha='right',size=10)
    ax.text(r+.012,y,f'{r:.1%}',color=sea,va='center',ha='left',weight='bold')
ax.set_yticks(ys,['No load','Low load','High load','Off-center load','Sliding load','Push','Combined stress'])
ax.set_xticks(np.linspace(.5,1,6));ax.set_xlim(.49,1.018);ax.set_ylim(6.6,-.6)
ax.xaxis.set_major_formatter(PercentFormatter(1));ax.grid(axis='x',color=grid)
ax.legend(frameon=False,loc='lower left',bbox_to_anchor=(-.02,1.00),ncol=2)
ax.set_xlabel('Share of trials that stayed upright and settled near the starting point',labelpad=8)
fig.text(.05,.046,'Combined stress applied a push during a load shift with weaker motors, less grip and longer command delays.',size=10,color=slate)
fig.savefig(RES/'comparison.png',dpi=160);plt.close(fig)

f=read('unseen_cases')
fig,axs=plt.subplots(3,1,figsize=(10.8,8.1),sharex=True)
fig.subplots_adjust(left=.14,right=.96,top=.775,bottom=.145,hspace=.16)
fig.text(.052,.925,'A push after a 35% reduction in drive',fontsize=19,weight='bold')
fig.text(.052,.875,'Trial 96  /  41 cm center of mass height  /  1.65° of gear play  /  10 ms command delay',color=slate)
for k,lab,ls,color in [(14,'Estimates frozen at 2.5 s','--',orange),(13,'Continuous identification','-',sea)]:
    t=simulate(f.loc[96,PARAMS].values,k,np.zeros(14),trace=True)
    t.to_csv(RES/f'drive_case_{k}.csv',index=False)
    outcome=read('endurance')
    z=outcome[(outcome.id==96)&(outcome.controller.str.endswith('online' if k==13 else '2.5 s'))].iloc[0]
    assert abs(t.B.iloc[-1]-z.B)<.01
    for ax,field,factor in zip(axs,['B','error_deg','v'],[1,1,100]):
        ax.plot(t.t,t[field]*factor,ls=ls,lw=1.9,c=color,label=lab)
for ax,lab in zip(axs,['Response estimate\n(rad/s² per unit drive)','Balance error (°)','Speed (cm/s)']):
    ax.set_ylabel(lab,labelpad=10,fontsize=10)
    ax.grid(axis='y',color=grid)
    ax.axvline(2.5,color=slate,ls=':',lw=1.5)
    ax.axvspan(3,3.1,color='#f2cc76',alpha=.75,lw=0)
    ax.set_xlim(0,10);ax.set_xticks(range(11))
axs[-1].set_xlabel('Elapsed time (s)',labelpad=7)
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
fig.legend(handles=axs[0].get_lines()[:2]+[Line2D([],[],c=slate,ls=':',label='Drive reduced'),Patch(facecolor='#f2cc76',label='Push')],
  loc='lower left',bbox_to_anchor=(.037,.789),ncol=4,frameon=False,fontsize=10.5)
fig.text(.052,.043,'Both runs stayed upright. Final-second RMS speed was 2.0 cm/s with continuous updates and 44.5 cm/s with frozen estimates.',color=slate,size=10)
fig.savefig(RES/'drive_change.png',dpi=160)
