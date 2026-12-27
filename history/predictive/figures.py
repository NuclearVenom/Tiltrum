from validate import *
from timings import get_trace
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import PercentFormatter
ink,grey,teal,orange,blue,line='#183148','#516879','#006e63','#b45226','#4c65a1','#dce5eb'
plt.rcParams.update({'font.size':11,'text.color':ink,'axes.labelcolor':ink,'axes.spines.top':False,
    'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':line,'xtick.color':grey,
    'ytick.color':ink,'xtick.major.size':0,'ytick.major.size':0,'axes.axisbelow':True})
def start(height,heading,note):
    fig=plt.figure(figsize=(11.6,height))
    fig.text(.047,.927,heading,fontsize=18,weight='bold')
    fig.text(.047,.874,note,color=grey)
    return fig

fig=start(7.5,'Most of the improvement came under combined stress',
          '1,024 new simulated robot designs   /   7 matched conditions per design   /   10 seconds per test')
ax=fig.add_axes([.205,.18,.57,.55])
t=read('by_condition').set_index('scenario')/1024
y=np.arange(7)
ax.hlines(y,t[BASE],t[FULL],color='#adc0c9',lw=3)
ax.scatter(t[BASE],y,s=92,c='white',edgecolor=orange,lw=2,label='Original adaptive controller',zorder=3)
ax.scatter(t[FULL],y,s=47,c=teal,marker='D',label='Predictive controller',zorder=4)
ax.set_xlim(.75,1.007);ax.set_xticks(np.arange(.75,1.01,.05));ax.xaxis.set_major_formatter(PercentFormatter(1))
ax.set_ylim(6.65,-.66)
ax.set_yticks(y,['Empty','Low load','High load','Off-center load','Sliding load','Push','Combined stress'])
ax.grid(axis='x',color=line)
ax.legend(loc='lower left',frameon=False,bbox_to_anchor=(-.02,1.022),ncol=2)
for x,field,color,name in [(1.105,BASE,orange,'Original'),(1.30,FULL,teal,'Predictive')]:
    ax.text(x,1.06,name,color=color,ha='right',weight='bold',transform=ax.transAxes)
    for pos,v in enumerate(t[field]):
        ax.text(x,pos,f'{v:.2%}',transform=ax.get_yaxis_transform(),ha='right',va='center',color=color)
ax.set_xlabel('Passed all balance and recovery criteria',labelpad=10)
fig.text(.047,.048,'Combined stress included a moving load, a push, weaker drive, reduced grip and longer command delay.',fontsize=10,color=grey)
fig.savefig(RES/'comparison.png',dpi=150);plt.close(fig)
p=read('cases')
fig=start(8.4,'A push and a sliding load on the same robot','Case 237   /   611 g body   /   289 g sliding payload   /   0.65° gear play   /   15 ms command delay')
axes=fig.subplots(3,1,sharex=True)
fig.subplots_adjust(top=.776,left=.15,right=.96,hspace=.24,bottom=.14)
for key,c,style in [(BASE,orange,'--'),(SAT,blue,':'),(FULL,teal,'-')]:
    tr=get_trace(p,237,KIND[key]); tr.to_csv(RES/f'case237_{KIND[key]}.csv',index=False)
    for ax,mul,field in zip(axes,[1,100,100],['error_deg','v','cmd']):
        ax.plot(tr.t,tr[field]*mul,style,lw=1.8,color=c)
for ax,label in zip(axes,['Balance error (°)','Speed (cm/s)','Torque request (%)']):
    ax.set_ylabel(label)
    ax.set_xlim(2.75,6.5)
    ax.set_xticks(np.arange(3,6.6,.5))
    ax.axvspan(3,3.48,color='#f6e6bc',alpha=.76,lw=0)
    ax.grid(axis='y',color=line)
    ax.axhline(0,c=grey,lw=.7,alpha=.45)
axes[-1].set_xlabel('Time since start (s)',labelpad=9)
fig.legend(handles=[Line2D([],[],color=orange,ls='--',label='Original'),Line2D([],[],color=blue,ls=':',label='Saturation only'),
                    Line2D([],[],color=teal,label='Both predictors'),Patch(color='#f6e6bc',label='Load moves after push begins')],
           loc='lower left',bbox_to_anchor=(.034,.79),ncol=4,frameon=False)
fig.text(.047,.038,'The first two traces end at the 35° limit. This case illustrates a recovery with both predictors. Full results include losses too.',fontsize=10,color=grey)
fig.savefig(RES/'recovery.png',dpi=150)
