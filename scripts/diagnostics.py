"""Optional analysis of the CSV produced by C++. Does not simulate or solve."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

out = Path(sys.argv[1] if len(sys.argv)>1 else "output")
with (out/"trajectory.csv").open() as handle:
    records = list(csv.DictReader(handle))
rows = [r for r in records if r['stage']=='Transport']
def values(name):
    return np.array([float(r[name]) for r in rows])

t = values("t_s")
t -= t[0]
ink,grey = '#111111','#555555'
modes = {'Limited navigation':'#f4f4f4','Deceleration':'#dddddd','Waiting':'#bfbfbf'}
plt.rcParams.update({'text.color':ink,'xtick.color':grey,'ytick.color':grey,
                     'font.size':11,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.spines.left':False,'axes.spines.bottom':False})
fig, axes=plt.subplots(4,1,figsize=(13,8),sharex=True)
fig.subplots_adjust(left=.077,right=.972,top=.805,bottom=.095,hspace=.48)
fig.text(.038,.94,'Transport · 10 trolleys',fontsize=21,weight='bold')
series = [('F','Follower',ink,'-'), ('L','Leader',grey,'--')]
lines=[Line2D([],[],color=c,lw=2,ls=ls,label=k) for _,k,c,ls in series]
masks=[Patch(facecolor=c,label=k) for k,c in modes.items()]
fig.legend(handles=lines+masks,loc='upper left',bbox_to_anchor=(.03,.915),frameon=False,ncol=5)
for ax, label in zip(axes,['Velocity (m/s)','Heading relative to stack (°)',
                            'Spacing error (cm)','Pedestrian gap (m)']):
    ax.set_title(label,loc='left',fontsize=12,weight='bold',pad=7)
    ax.tick_params(length=0,pad=7)
    ax.grid(axis='y',color='#aaaaaa',alpha=.32,lw=.7)
    ax.axhline(0,color='#bbbbbb',lw=.8)
    for j,row in enumerate(rows):
        if row['mode'] in modes:
            ax.axvspan(t[j],t[j]+.1001,fc=modes[row['mode']],lw=0,zorder=-2)
for robot,_,color,style in series:
    axes[0].plot(t,values('v'+robot),color=color,lw=1.8,ls=style)
    axes[1].plot(t,np.rad2deg(values('phi'+robot+'_rad')),color=color,lw=1.7,ls=style)
axes[0].set_yticks([0,.3,.6]);axes[0].set_ylim(-.1,.72)
axes[1].set_yticks([-30,0,30])
axes[1].set_ylim(-41,41)
axes[2].plot(t,100*values('spacing_error_m'),color=ink,lw=1.35)
axes[2].set_yticks([-3,0,3])
axes[3].plot(t,values('person_gap_m'),color=ink,lw=1.65)
axes[3].set_ylim(bottom=0)
axes[3].set_xlim(0,t[-1]+.1)
axes[3].set_xlabel('Time (s)',labelpad=9)
fig.savefig(out/'transport-traces.png',dpi=150)
