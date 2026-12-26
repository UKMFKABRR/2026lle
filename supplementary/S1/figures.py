"""Regenerate the search, gait tracking, paired profile and replay timing plots."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import csv
from replicate import OUT, write_csv

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,
 'axes.spines.right':False,'axes.edgecolor':'#627780','axes.linewidth':.6,
 'axes.labelcolor':'#1f333b','text.color':'#142b36','xtick.color':'#344a54',
 'ytick.color':'#344a54','xtick.major.size':3,'ytick.major.size':3,
 'axes.titleweight':'bold','axes.titlesize':10,'legend.frameon':False,
 'pdf.fonttype':42,'pdf.compression':8})
blue,teal,amber,ink='#254c77','#00837e','#ba4a1c','#213843'
def read(name):
    with (OUT/(name+'.csv')).open() as f:
        return list(csv.DictReader(f))
def values(rows,col):
    return np.array([float(r[col]) for r in rows])
def save(fig,name):
    fig.savefig(OUT/(name+'.pdf'),bbox_inches='tight',pad_inches=.045,
                metadata={'Creator':'Matplotlib','CreationDate':None})
    plt.close(fig)

def geometry():
    records=read('training_grid')
    fig,axes=plt.subplots(1,2,figsize=(7.25,3.6),sharey=True)
    fig.subplots_adjust(left=.11,right=.98,wspace=.12,bottom=.25,top=.9)
    for idx,(ax,j) in enumerate(zip(axes,('hip','knee'))):
        rows=[r for r in records if r['joint']==j]
        x,y=values(rows,'k_min'),values(rows,'phi_min')
        tested=np.array([bool(r['bo_order']) for r in rows])
        keep=values(rows,'score')<=1
        rect=values(rows,'selected')>0
        for placed,colour in ((~keep,'#c7cdd4'),(keep,teal)):
            ax.scatter(x[placed],y[placed],s=8,c=colour,lw=0)
        ax.scatter(x[tested],y[tested],s=24,facecolor='none',edgecolor=ink,lw=.65)
        xmin,xmax=x[rect].min(),x[rect].max()
        ymin,ymax=y[rect].min(),y[rect].max()
        ax.add_patch(Rectangle((xmin-.173,ymin-11.5),xmax-xmin+.346,ymax-ymin+23,
                               fill=False,color=amber,lw=1.45))
        ax.set(xlim=(.99,8.26),ylim=(173,930),yticks=range(200,901,100),
               xticks=[1.25,2.75,4.25,5.75,7.25],xlabel='Input gain (V)')
        ax.set_title(f"{'AB'[idx]}   {j.capitalize()}   /   {tested.sum()} evaluations",loc='left')
    axes[0].set_ylabel('Layer thickness (deg/s²)')
    legend=[Line2D([],[],marker='o',ms=4,mec='none',mfc=c,ls='') for c in ('#c7cdd4',teal)]
    legend.extend([Line2D([],[],marker='o',ms=6,mec=ink,mfc='none',ls=''),Rectangle((0,0),1,1,ec=amber,fc='none',lw=1.5)])
    fig.legend(legend,['Above limit','Within limit','Bayesian trial','Selected range'],
               loc='lower center',ncol=4,handletextpad=.4,columnspacing=1.4)
    save(fig,'search')

def traces():
    fig,axs=plt.subplots(2,2,figsize=(7.25,4.35),sharex=True)
    fig.subplots_adjust(left=.1,right=.98,wspace=.24,hspace=.22,bottom=.21,top=.91)
    for col,j in enumerate(['hip','knee']):
        t,ref,fix,dual,*_=np.load(OUT/(j+'_gait.npz'))['trace'].T
        top,bot=axs[:,col]
        top.set_title('AB'[col]+'   '+j.capitalize(),loc='left')
        top.plot(t,dual,color=teal,lw=2.3)
        top.plot(t,ref,color=ink,lw=.95,ls=(0,(4,3)))
        bot.plot(t,ref-fix,color=blue,lw=1.05)
        bot.plot(t,ref-dual,color=amber,lw=.68)
        bot.set_xlabel('Time (s)')
        for ax in (top,bot):
            for a,b in [(4,7),(10,15)]:
                ax.axvspan(a,b,color='#e8edf0',zorder=-1)
            ax.set_xticks(np.arange(0,21,5))
            ax.set_xlim(0,20)
            ax.grid(axis='y',lw=.35,color='#c9d6db')
        if col==0:
            top.set_ylabel('Angle (deg)')
            bot.set_ylabel('Error (deg)')
    fig.legend([*axs[0,0].lines,*axs[1,0].lines],
        ['Dual angle','Reference','Fixed error','Dual error'],ncol=4,loc='lower center',columnspacing=1.35)
    save(fig,'tracking')

def compare():
    rows=[r for r in read('reference_test') if r['profile']=='comfortable' and float(r['period_s'])==2.5]
    fig,axs=plt.subplots(1,2,figsize=(7.2,2.97))
    fig.subplots_adjust(left=.1,right=.975,bottom=.19,top=.875,wspace=.35)
    for idx,(ax,j) in enumerate(zip(axs,('hip','knee'))):
        data={(r['source'],r['controller']):r for r in rows if r['joint']==j}
        sources=sorted({i for i,c in data})
        fixed=[data[i,'matched'] for i in sources]
        dual=[data[i,'dual'] for i in sources]
        x=100*(values(dual,'tv_V_s')/values(fixed,'tv_V_s')-1)
        y=100*(1-values(dual,'rmse_deg')/values(fixed,'rmse_deg'))
        assert len(x)==41 and np.all(x>0) and np.all(y>0)
        ax.scatter(x,y,s=21,c=teal if idx==0 else blue,lw=.4,edgecolor='white',alpha=.88,zorder=3)
        ax.set_title('AB'[idx]+'   '+j.capitalize(),loc='left')
        ax.set_xlabel('Increase in voltage variation (%)')
        ax.set_ylabel('Reduction in RMSE (%)')
        ax.set_xlim(0,4 if idx==0 else 2.4)
        ax.set_ylim((8.,8.88) if idx==0 else (4.35,4.625))
        ax.grid(lw=.38,color='#d7e0e2')
    save(fig,'profiles')

def timing():
    rows=[r for r in read('reference_test') if r['profile']=='comfortable' and r['joint']=='hip' and r['controller']=='dual']
    fig,axs=plt.subplots(1,2,figsize=(7.2,2.85))
    fig.subplots_adjust(left=.11,right=.98,bottom=.20,top=.855,wspace=.34)
    idx={(r['source'],float(r['period_s'])):r for r in rows}
    time=[2.,2.5,3.]
    for ax,metric,title,label in zip(axs,('rmse_deg','sat_pct'),('A   Hip tracking error','B   Hip voltage clipping'),('RMSE (deg)','Samples at limit (%)')):
        for pid in sorted({i for i,t in idx}):
            y=[float(idx[pid,t][metric]) for t in time]
            mark=pid=='WBDS26'
            ax.plot(time,y,'o-',ms=4.4 if mark else 2.5,color=amber if mark else blue,
                    lw=1.5 if mark else .7,alpha=1 if mark else .33,zorder=4 if mark else 2)
            if mark:
                ax.text(2.06,y[0],'WBDS26',va='center',color=amber,fontsize=8.5,weight='bold')
        ax.set_title(title,loc='left')
        ax.set_xlabel('Replay period (s)')
        ax.set_ylabel(label)
        ax.set_xticks(time)
        ax.set_xlim(1.93,3.08)
        ax.set_ylim((-.006,.35) if metric=='rmse_deg' else (-.35,14))
        ax.grid(axis='y',lw=.38,color='#d7e0e2')
    save(fig,'timing')

if __name__=='__main__':
    geometry()
    traces()
    compare()
    timing()
