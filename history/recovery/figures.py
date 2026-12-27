"""Static figures for the test report."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
from validate import *
from timings import get_trace
ink='#193545'; slate='#4a646e'; teal='#087b73'; orange='#b54e23'; grid='#dde5e6'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,'axes.spines.right':False,
    'axes.spines.left':False,'axes.edgecolor':grid,'text.color':ink,'axes.labelcolor':slate,'xtick.color':slate,
    'ytick.color':slate,'xtick.major.size':0,'ytick.major.size':0,'axes.titleweight':'bold'})
def plot_cases():
    p=read('cases')
    fig,axes=plt.subplots(2,2,figsize=(11.2,6.2),sharex=True,sharey='row')
    fig.subplots_adjust(left=.09,right=.97,top=.76,bottom=.17,hspace=.16,wspace=.105)
    fig.text(.055,.923,'The same correction can help one robot and hurt another',weight='bold',size=17)
    fig.text(.055,.867,'Combined stress   /   A push and a load shift start at 3 s. The dotted line marks the onset of a sustained warning.',color=slate)
    for col,(i,title) in enumerate([(461,'Case 461   ·   Recovery prevents a fall'),(1224,'Case 1224   ·   Recovery introduces a fall')]):
        ax,low=axes[:,col]
        ax.set_title(title,loc='left',pad=11,fontsize=11)
        for a in [ax,low]:
            a.grid(axis='y',color=grid,lw=.85)
            a.axvspan(3,3.48,color='#f2eee2',zorder=-1)
            a.set_xlim(2.75,5.8)
        ax.set_ylim(-.8,37)
        ax.set_yticks([0,10,20,30,35])
        low.set_ylim(-3.5,1.18)
        low.set_yticks([-3,-2,-1,0,1])
        low.axhline(0,color=slate,lw=1)
        low.set_xlabel('Time (s)',labelpad=6)
        for method,kind,color,line in [(BASE,23,orange,'--'),(FULL,22,teal,'-')]:
            t=get_trace(p,i,kind)
            t.to_csv(RES/f'case{i}_{kind}.csv',index=False,float_format='%.10g')
            ax.plot(t.t,t.error_deg.abs(),line,lw=2.1,color=color,label=method)
            low.plot(t.t,t.margin,line,lw=1.7,color=color)
            if t.warning.any():
                start=t.t[t.warning==1].iloc[0]
                for panel in [ax,low]:panel.axvline(start,lw=1.6,color=color,ls=':')
                last=t.iloc[-1]
                ax.scatter([last.t],[abs(last.error_deg)],s=42,c=color,marker='x',lw=2,zorder=5)
    axes[0,0].set_ylabel('Absolute balance error (°)',labelpad=8)
    axes[1,0].set_ylabel('Estimated drive reserve',labelpad=8)
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='lower center',ncol=2,frameon=False,bbox_to_anchor=(.5,0),handlelength=3)
    fig.savefig(RES/'traces.png',dpi=165)
    plt.close(fig)
def plot_bins():
    d=read('reserve_bins')
    d=d[d.method==BASE]
    fig,ax=plt.subplots(figsize=(9.8,4))
    fig.subplots_adjust(left=.22,right=.94,top=.72,bottom=.20)
    fig.text(.045,.873,'Lower estimated reserve predicts more falls',fontsize=17,weight='bold')
    fig.text(.045,.781,'Combined stress   /   Monitor only   /   1,479 trials still running at 3.5 s',color=slate,fontsize=11)
    y=np.arange(4)
    vals=(d.falls_1s/d.n).values
    ax.barh(y,vals,height=.57,color=[orange,'#df8a56','#4c9894',teal])
    ax.set_yticks(y,['Zero or below','Over 0 to 0.25','Over 0.25 to 0.5','Over 0.5'])
    ax.set_xlim(0,1.13)
    ax.invert_yaxis()
    ax.xaxis.set_major_formatter(PercentFormatter(1))
    ax.set_xticks(np.arange(0,1.01,.25))
    ax.set_axisbelow(True)
    ax.grid(axis='x',color=grid)
    for i,r in enumerate(d.itertuples()):
        ax.text(vals[i]+.023,i,f'{vals[i]*100:.1f}%   ({r.falls_1s} / {r.n:,})',va='center',weight='bold')
    ax.set_xlabel('Share crossing the 35° cutoff in the following second',labelpad=11)
    fig.savefig(RES/'reserve.png',dpi=155)
    plt.close(fig)
if __name__=='__main__':
    plot_cases()
    plot_bins()
