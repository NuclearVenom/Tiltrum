"""Two offline figures for the final locked comparison."""
from final_test import *
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter

ink,muted,line,teal,orange='#142f42','#476374','#dae4e8','#00796c','#b24820'
plt.rcParams.update({'text.color':ink,'axes.labelcolor':ink,'axes.spines.top':False,'axes.spines.right':False,
    'axes.spines.left':False,'axes.edgecolor':line,'xtick.color':muted,'ytick.color':ink,'font.size':11,
    'axes.axisbelow':True,'axes.grid':False,'savefig.facecolor':'white','xtick.major.size':0,'ytick.major.size':0})
nd=pd.read_csv(FINAL/'design_uncertainty.csv').sort_values('rate')
fig,ax=plt.subplots(figsize=(10.8,6.7))
fig.subplots_adjust(top=.79,left=.23,right=.90,bottom=.18)
fig.text(.045,.91,'Balance and recovery on 128 unfamiliar robot designs',size=19,weight='bold')
fig.text(.045,.85,'Each controller faced the same 896 trials across seven load and disturbance conditions.',color=muted)
y=np.arange(len(nd))
for yi,(_,row) in enumerate(nd.iterrows()):
    color=teal if row.method==REVISED else (orange if row.method==LAST else '#62829a')
    ax.barh(yi,row.rate,height=.44,color=color,alpha=.22)
    ax.plot([row.q025,row.q975],[yi,yi],lw=2,c=color)
    ax.scatter(row.rate,yi,c=color,s=48,zorder=4)
    ax.text(1.02,yi,f'{100*row.rate:.1f}%',ha='left',va='center',weight='bold',color=ink)
ax.set_yticks(y,nd.method); ax.set_xticks(np.arange(0,1.01,.2))
ax.set_xlim(0,1); ax.xaxis.set_major_formatter(PercentFormatter(1))
ax.xaxis.grid(True,color=line); ax.set_xlabel('Trials meeting every recovery criterion',labelpad=8)
fig.text(.045,.045,'Lines show 95% bootstrap intervals from resampling whole designs. They exclude physical model error.',color=muted,fontsize=10)
fig.savefig(FINAL/'controller_comparison.png',dpi=160)
plt.close(fig)
f=pd.read_csv(FINAL/'test_cases.csv',float_precision='round_trip')
fig,axs=plt.subplots(2,1,figsize=(10.8,7.0),sharex=True)
fig.subplots_adjust(top=.75,left=.12,right=.96,bottom=.16,hspace=.20)
fig.text(.045,.915,'Two controllers respond to the same moving load',size=19,weight='bold')
fig.text(.045,.857,'Trial 3686   /   1.24 kg body   /   46 mm wheel radius   /   0.70 kg payload shifts 9.4 cm',color=muted)
for method,color,ls in [(REVISED,teal,'-'),(LAST,orange,'--')]:
    t=replay(f,3686,method)
    t.to_csv(FINAL/('trial_3686_'+method.replace(' ','_')+'.csv'),index=False)
    for ax,key,factor in zip(axs,['error_deg','x'],[1,100]):
        ax.plot(t.t,t[key]*factor,c=color,lw=2,ls=ls,label=method)
for ax,lab in zip(axs,['Balance error (°)','Position (cm)']):
    ax.grid(axis='y',color=line); ax.set_ylabel(lab)
    ax.axvspan(3,3.48,color='#eccb76',alpha=.32,zorder=-2)
    ax.axvspan(9,10,color='#c7d8e6',alpha=.47,zorder=-2)
    ax.set_xlim(0,10); ax.set_xticks(range(11)); ax.axhline(0,color=ink,alpha=.4,lw=.8)
axs[-1].set_xlabel('Elapsed time (s)',labelpad=7)
from matplotlib.patches import Patch
fig.legend(handles=axs[0].get_lines()[:2]+[Patch(facecolor='#f7e8b9',label='Load in motion'),Patch(facecolor='#d9e6ed',label='Scoring window')],
           loc='lower left',ncol=4,frameon=False,bbox_to_anchor=(.035,.756))
fig.text(.045,.042,'Both stayed upright. In the last second, RMS speed was 1.7 cm/s with the retuned guard and 33.8 cm/s with radius scheduling.',color=muted,fontsize=10)
fig.savefig(FINAL/'load_shift.png',dpi=160)
