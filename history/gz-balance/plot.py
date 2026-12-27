"""Optional scientific figure. Requires Matplotlib with NumPy on the analysis host."""
from pathlib import Path
from csv import DictReader
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
from matplotlib.lines import Line2D
out=Path('results')
with open(out/'traces.csv') as f:
    runs=[r for r in DictReader(f) if int(float(r['id']))==6]
ink='#183544';grey='#506675';teal='#057669';rust='#b24920'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
 'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#d9e3e5','axes.labelcolor':grey,
 'xtick.color':grey,'ytick.color':grey,'xtick.major.size':0,'ytick.major.size':0,'text.color':ink})
fig,axes=plt.subplots(3,1,figsize=(10,6.7),sharex=True)
fig.subplots_adjust(left=.148,right=.96,bottom=.105,top=.772,hspace=.19)
fig.text(.052,.924,'Both robots recovered, but one turned 24°',weight='bold',size=18)
fig.text(.052,.876,'Gazebo trial 6   /   The shaded interval marks the push and payload shift starting at 3 seconds.',color=grey,size=10.5)
for ax,label in zip(axes,['Balance error (°)','Heading (°)','Sideways drift (cm)']):
    ax.axvspan(3,3.48,color='#f1ebdc',lw=0)
    ax.grid(axis='y',color='#dbe4e7',lw=.85)
    ax.set_xlim(0,10)
    ax.set_ylabel(label,labelpad=11)
    ax.xaxis.set_major_locator(MultipleLocator(1))
for imb,col,style in [(.05,rust,'-'),(0.,teal,'--')]:
    raw=[r for r in runs if float(r['imbalance'])==imb]
    def a(k):return np.array([float(r[k]) for r in raw])
    for ax,y in zip(axes,[np.rad2deg(a('error_rad')),np.rad2deg(a('yaw')),100*a('y')]):
        ax.plot(a('sec'),y,lw=1.8,ls=style,color=col)
axes[0].set_yticks([-8,-4,0,4,8])
axes[1].set_yticks([-20,-10,0,10,20])
axes[2].set_yticks([-6,-4,-2,0])
axes[2].set_xlabel('Simulation time (s)',labelpad=7)
fig.legend(handles=[Line2D([0],[0],color=teal,ls='--',lw=2,label='Equal motor ratings'),Line2D([0],[0],color=rust,lw=2,label='Left motor +5%, right motor −5%')],
           loc='upper left',frameon=False,ncol=2,bbox_to_anchor=(.04,.852),handlelength=3)
fig.savefig(out/'drift.png',dpi=145)
