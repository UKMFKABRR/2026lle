"""Regenerate the controller schematic and the two worked fuzzy-inference diagrams."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib.lines import Line2D
from replicate import OUT, PARAM, transition, trajectory, RULE_K, RULE_P, DT, T, Y, MF, W

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,
    'axes.spines.right':False,'axes.edgecolor':'#637a85','axes.linewidth':.6,
    'axes.labelcolor':'#1f333b','text.color':'#142b36','xtick.color':'#344a54',
    'ytick.color':'#344a54','xtick.major.size':3,'ytick.major.size':3,
    'axes.titleweight':'bold','axes.titlesize':10,'legend.frameon':False,
    'pdf.fonttype':42,'pdf.compression':8})
ink,teal,orange,blue='#1b3443','#007a75','#b94315','#285784'
colors=['#244d7a','#368bb3','#758793','#ba6223','#935064']
def save(fig,name):
    fig.savefig(OUT/(name+'.pdf'),bbox_inches='tight',pad_inches=.055,
                metadata={'Creator':'Matplotlib','CreationDate':None})
    plt.close(fig)

def diagram():
    fig,ax=plt.subplots(figsize=(8.7,7.65))
    fig.subplots_adjust(0,0,1,1)
    ax.set(xlim=(0,120),ylim=(0,105))
    ax.axis('off')
    def box(x,y,w,h,title,detail,c=teal,fill='#ffffff'):
        ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.01,rounding_size=1.1',
                    facecolor=fill,edgecolor=c,linewidth=1.05))
        ax.text(x+w/2,y+h*.702,title,ha='center',va='center',color=c,weight='bold',fontsize=10.3)
        ax.text(x+w/2,y+h*.295,detail,ha='center',va='center',color=ink,fontsize=10.0)
    def arrow(points,c=ink,ds=False):
        if len(points)>2:
            ax.plot(*zip(*points[:-1]),lw=1.08,color=c,ls='--' if ds else '-')
        ax.add_patch(FancyArrowPatch(*points[-2:],arrowstyle='-|>',mutation_scale=11,
                       color=c,lw=1.08,shrinkA=0,shrinkB=.5,ls='--' if ds else '-'))
    def note(x,y,t,c=ink):
        ax.text(x,y,t,ha='center',va='center',fontsize=9.7,color=c)
    def title(x,y,t,c):
        ax.text(x,y,t,ha='left',va='center',weight='bold',fontsize=12.1,color=c)
    def dot(x,y):
        ax.add_patch(plt.Circle((x,y),.42,color=ink,zorder=6))
    def add(x,y,mark):
        ax.add_patch(plt.Circle((x,y),2.12,fc='white',ec=ink,lw=1.1))
        note(x,y,mark)
    for y,h,c,fc in [(60,44,blue,'#f1f6fb'),(1,56,teal,'#eff8f6')]:
        ax.add_patch(FancyBboxPatch((.6,y),118.8,h,boxstyle='round,pad=.01,rounding_size=1.9',
                        edgecolor=c,facecolor=fc,lw=.85))
    title(3,100,'A    Offline Bayesian range selection',blue)
    note(97,100,'Separate hip and knee searches',blue)
    box(4,84,29,11,'Select grid pair',r'Fixed $(k_u,\phi)$',blue)
    box(44,84,31,11,'Simulate joint',r'20 s on WBDS01',blue)
    box(86,84,29,11,'Score tracking',r'$g=E/E^0$',blue)
    arrow([(33,89.5),(44,89.5)])
    arrow([(75,89.5),(86,89.5)])
    note(80.5,91.7,r'$r-q$')
    box(85,63.2,31,11,'Fit Gaussian process',r'$L=\mu-2\sigma,\ U=\mu+2\sigma$',blue)
    arrow([(100.5,84),(100.5,74.2)])
    note(102.4,79.1,r'$g$')
    arrow([(85,71.1),(79.5,71.1),(79.5,79.5),(18.5,79.5),(18.5,84)])
    note(46.7,81.15,'Boundary or confirmation trial')
    box(20,63.2,41,11,'Extract output limits','Largest verified rectangle',blue)
    arrow([(85,66.5),(61,66.5)])
    note(72.5,68.3,'Search ends')
    title(3,53.5,'B    Online joint control',teal)
    note(99,53.5,'Update every 1 ms',teal)
    arrow([(53,63.2),(53,57.8),(63,57.8),(63,45)],'#72477b',True)
    note(71.4,53.3,r'$[k_{u,\min},\, k_{u,\max}]$','#72477b')
    arrow([(41.5,63.2),(41.5,59.2),(45.5,59.2),(45.5,27.4),(49,27.4)],'#72477b',True)
    note(39,28.7,r'$[\phi_{\min},\,\phi_{\max}]$','#72477b')
    add(10,31,r'$\Sigma$')
    note(5,33.3,r'$r$')
    arrow([(2,31),(7.88,31)])
    note(8.1,27.7,r'$-$')
    arrow([(12.12,31),(15.5,31),(15.5,40),(19,40)])
    dot(15.5,31)
    note(14,32.8,r'$e$')
    box(19,35,24,10,'Sliding variable',r'$S=\ddot e+50\dot e+625e$')
    box(49,35,28,10,'Mamdani FIS 1',r'$S,D(S)\to\kappa\to k_u$')
    box(49,19.5,28,10,'Mamdani FIS 2',r'$e,D(e)\to\rho\to\phi$')
    arrow([(43,40),(49,40)])
    arrow([(15.5,31),(15.5,24.5),(49,24.5)])
    arrow([(44.2,40),(44.2,32.3),(86,32.3)])
    note(80.3,33.9,r'$S$')
    dot(44.2,40)
    box(86,25.5,29,14,'Control law',r'$\frac{H}{\beta}+k_u\,\mathrm{sat}(S/\phi)$')
    arrow([(77,40),(82.2,40),(82.2,37),(86,37)])
    note(79.7,42.1,r'$k_u$')
    arrow([(77,24.5),(82.2,24.5),(82.2,28),(86,28)])
    note(79.6,22.65,r'$\phi$')
    box(86,42.6,29,7.7,'Compensation',r'$H$ from Eq. (4)')
    arrow([(100.5,42.6),(100.5,39.5)])
    box(86,10,29,10,'Voltage limit',r'$u_a=\mathrm{clip}(u,\pm12\,\mathrm{V})$')
    arrow([(100.5,25.5),(100.5,20)])
    note(102.4,22.85,r'$u$')
    add(79,15,r'$+$')
    arrow([(86,15),(81.12,15)])
    note(83.6,16.9,r'$u_a$')
    arrow([(79,9),(79,12.88)])
    note(79,7.5,r'$w$')
    box(49,10,23,8,'Joint model',r'$G(s)$')
    arrow([(76.88,15),(72,15)])
    box(18,10,24,8,'Measurement',r'$\widetilde X=X+\nu$')
    arrow([(49,14),(42,14)])
    note(45.5,16,r'$X$')
    arrow([(18,14),(10,14),(10,28.88)])
    note(59.5,4.7,'Measured position, velocity and acceleration close the feedback loop.',teal)
    save(fig,'architecture')


def sample(joint,idx):
    # Recover the exact noise-free states before adding the original sensor noise.
    trace=np.load(OUT/f'{joint}_gait.npz',allow_pickle=False)['trace']
    A=transition(*PARAM[joint][0])
    ref=trajectory(joint,'gait')
    x=ref[0,:3].copy()
    noise=np.random.default_rng(7).normal(size=(len(T),3))*[.02,.5,10]
    for k in range(idx+1):
        assert abs(x[0]-trace[k,3])<1e-10
        e,ed,edd=ref[k,:3]-(x+noise[k])
        S=edd+50*ed+625*e
        if k==0: sf,ef=S,e
        Ds,De=50*(S-sf),50*(e-ef)
        sf+=DT*Ds
        ef+=DT*De
        x=A[:,:3]@x+A[:,3]*(trace[k,7]+trace[k,8])
    return np.clip([.0512*S,.0000256*Ds,50*e,.05*De],-1,1),trace[idx,4:6]

def diagrams():
    fig,ax=plt.subplots(4,2,figsize=(7.15,6.5))
    fig.subplots_adjust(left=.095,right=.975,top=.873,wspace=.19,hspace=.60,bottom=.088)
    out,oa=plt.subplots(2,2,figsize=(7.15,4.85))
    out.subplots_adjust(left=.095,right=.97,top=.84,wspace=.19,hspace=.43,bottom=.135)
    c=np.arange(-1,1.1,.5)
    x=np.linspace(-1,1,201)
    terms=[r'$S$',r'$D(S)$',r'$e$',r'$D(e)$']
    with (OUT/'selection.csv').open() as f:
        ranges={r['joint']:[float(r[k]) for k in ['k_low','k_high','phi_low','phi_high']]
                for r in csv.DictReader(f) if float(r['ceiling_factor'])==1}
    log=[]
    for col,joint in enumerate(['hip','knee']):
        inputs,actual=sample(joint,10250)
        grades=np.maximum(0,1-2*abs(inputs[:,None]-c))
        for a in [ax,oa]: a[0,col].set_title('AB'[col]+'   '+joint.title(),loc='left')
        for i,inp in enumerate(inputs):
            q=ax[i,col]
            for ci,co,grade in zip(c,colors,grades[i]):
                q.plot(x,np.maximum(0,1-2*abs(x-ci)),lw=1.35,color=co)
                if grade>0: q.scatter(inp,grade,s=32,fc=co,ec='white',lw=.7,zorder=5)
            q.axvline(inp,color=ink,lw=.95,ls='--')
            q.set(xlim=(-1.035,1.035),ylim=(-.04,1.08),xticks=c,yticks=[0,.5,1],
                  xlabel='Scaled '+terms[i]+f'  =  {inp:.3f}')
            q.tick_params(labelsize=8.25,pad=1)
            q.xaxis.labelpad=1
            if not col: q.set_ylabel('Grade')
        centroids=[]
        for k,rules in enumerate([RULE_K,RULE_P]):
            a,b=ranges[joint][2*k:2*k+2]
            firing=np.minimum(grades[2*k,:,None],grades[2*k+1,None,:])
            heights=np.array([firing[rules==i].max() for i in range(5)])
            agg=np.minimum(heights[:,None],MF).max(0)
            crisp=(agg@(W*Y))/(agg@W)
            centroids.extend([crisp,a+(b-a)*crisp])
            assert abs(centroids[-1]-actual[k])<1e-10
            q=oa[k,col]
            xx=a+(b-a)*Y
            for m,co in zip(MF,colors): q.plot(xx,m,color=co,lw=1,alpha=.8)
            q.fill_between(xx,agg,color=teal,alpha=.26)
            q.plot(xx,agg,color=teal,lw=1.6)
            q.axvline(actual[k],ls='--',color=ink,lw=1.15)
            q.set(xlim=(a-.02*(b-a),b+.02*(b-a)),ylim=(-.025,1.065),yticks=[0,.5,1],
                  xlabel=['Gain (V)','Thickness (deg/s²)'][k])
            q.tick_params(labelsize=8.25)
            q.text(.995,1.05,f'Centroid  {actual[k]:.2f}',ha='right',transform=q.transAxes,fontsize=8.8,
                   color=ink,bbox=dict(boxstyle='round,pad=.08',fc='white',alpha=.95,ec='none'))
            if not col: q.set_ylabel('Grade')
        log.append([joint,10.25,*inputs,*centroids])
    for f,labels in [(fig,['NL','NM','ZE','PM','PL']),(out,['VL','L','M','H','VH'])]:
        f.legend([Line2D([],[],color=co,lw=1.8) for co in colors],labels,ncol=5,loc='upper center')
    save(fig,'memberships')
    save(out,'centroids')
    with (OUT/'worked_sample.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['joint','time_s','scaled_S','scaled_DS','scaled_e','scaled_De','kappa','k_u_V','rho','phi_deg_s2'])
        w.writerows(log)

if __name__=='__main__':
    diagram()
    diagrams()
