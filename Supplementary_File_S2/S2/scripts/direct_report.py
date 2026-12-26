"""Recompute the Gazebo effort loop from its state log, then score the eight cycles."""
import argparse, csv, hashlib, json, math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/lle2026_bayesian'))
from lle2026_bayesian.model import GAIN, LAYER, centroid
from lle2026_bayesian.tuning import PARAMETERS, reference

JOINTS=('j_hip_r','j_knee_r','j_hip_l','j_knee_l')
COLS=('sim_ns','tick','joint','ref_deg','ref_d','ref_dd','ref_ddd','q_deg','vel_deg_s',
      'acc_deg_s2','error_deg','S','k_V','phi_deg_s2','raw_V','drive_V','current_A',
      'torque_Nm','observed_Nm')
window=slice(2500,22500)
h=.001
teal,ink,orange,gray='#006C73','#182D39','#B14318','#52666E'
plt.rcParams.update({'font.family':'DejaVu Sans','pdf.fonttype':42,'axes.labelcolor':ink,
                     'text.color':ink,'font.size':9,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#97ADB4',
                     'xtick.color':gray,'ytick.color':gray})

def require(x, msg):
    if not x: raise ValueError(msg)


def check(data, expected, what, bound=2e-7):
    err=float(np.max(abs(data-expected)))
    require(np.isfinite(err) and err<bound,f'{what}: discrepancy {err}')
    return err


def load(folder):
    protocol=json.loads((folder/'protocol.json').read_text())
    audit=json.loads((folder/'controller_audit.json').read_text())
    require((folder/'complete').exists(),'incomplete run')
    require(set(audit)=={'joint_state_broadcaster','bayesian_dfsm'} and
            audit['bayesian_dfsm']['state']=='active' and
            audit['bayesian_dfsm']['type']=='lle2026_dfsm/Direct' and
            set(audit['bayesian_dfsm']['claimed'])=={j+'/effort' for j in JOINTS},
            'Unexpected controller or effort owners')
    path=folder/'samples.csv'
    with path.open() as stream:
        require(tuple(stream.readline().strip().split(','))==COLS,'Unexpected columns')
        for n,line in enumerate(stream):
            require(line.split(',',3)[2]==JOINTS[n%4],'Joint names/order differ')
    raw=np.loadtxt(path,delimiter=',',skiprows=1,usecols=[i for i in range(len(COLS)) if i!=2])
    require(raw.shape==(100000,18) and np.isfinite(raw).all(),'Invalid samples')
    data=raw.reshape(25000,4,18)
    require(np.all(data[:,:,1]==np.arange(-2500,22500)[:,None]),'Missing frame')
    require(np.all(data[:,:,0]==data[0,0,0]+1e6*np.arange(25000)[:,None]),'Expected 1 ms timestamps')
    if protocol['camera']:
        frame=json.loads((folder/'frame.json').read_text())
        require((folder/'gazebo.png').exists() and
                data[2500,0,0]<=frame['sim_ns']<data[22500,0,0],'Invalid camera time')
    return protocol,data


def verify(protocol,data):
    d=protocol['actuator']
    maxima={}
    def test(name,got,want,eps=2e-7):
        maxima[name]=max(maxima.get(name,0.),check(got,want,name,eps))
    for j,name in enumerate(JOINTS):
        key=name.split('_')[1]
        plant,_,coef=PARAMETERS[key]
        b,a3,a2,a1,a0=plant
        t,idx,r,rd,rdd,jerk,q,v,a,e,s,k,phi,raw,volt,I,tau,obs=data[:,j,:].T
        test('WBDS01 trajectory and derivatives',data[window,j,2:6],reference(coef,.5 if j>=2 else 0))
        test('velocity difference',a[1:],np.diff(v)/h)
        test('error',e,r-q)
        de,dde=rd-v,rdd-a
        test('surface',s,dde+50*de+625*e)
        if protocol['mode']=='dual':
            box=protocol['ranges'][key]
            # Run the previous Python implementation on the recorded inputs.
            # The C++ plugin uses a separate implementation and this check covers every frame.
            for z,signal,lo,hi,fac,dfac,rules,label in [
                    (s,k,box[0],box[1],.0512,.0000256,GAIN,'gain_V'),
                    (e,phi,box[2],box[3],50.,.05,LAYER,'layer_deg_s2')]:
                f=z[0]
                expected=np.empty(len(z))
                for n,val in enumerate(z):
                    dz=50*(val-f)
                    f+=h*dz
                    expected[n]=lo+(hi-lo)*centroid(fac*val,dfac*dz,rules)
                test(label,signal,expected)
        else:
            test('gain_V',k,8.)
            test('layer_deg_s2',phi,200.)
        H=(jerk+50*dde+625*de)*a3+a2*a+a1*v+a0*q
        test('raw_V',raw,H/b+k*np.clip(s/phi,-1.,1.))
        test('clipped_V',volt,np.clip(raw,-d['voltage_cap_V'],d['voltage_cap_V']))
        alpha=np.exp(-h/d['lag_s'])
        targ=d[protocol['profile']][key+'_A_per_V']*volt
        test('current_A',I,alpha*np.r_[0.,I[:-1]]+(1-alpha)*np.clip(targ,-d['current_cap_A'],d['current_cap_A']))
        lim=protocol['effort_limit_Nm']
        test('torque_Nm',tau,np.clip(I*d['motor_Nm_per_A']*d['ratio']*d['efficiency'],-lim,lim))
        # In this UKM model the reported net effort includes viscous damping.
        test('Gazebo_net_effort_Nm',obs[1:],tau[:-1]-.05*np.deg2rad(v[1:]),1.e-6)
    return maxima


def write_rows(path,rows):
    with path.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def score(folder, check_only=False):
    prot,data=load(folder)
    err=verify(prot,data)
    rows=[]
    for j,name in enumerate(JOINTS):
        _,_,r,rd,rdd,jerk,q,v,a,e,s,k,phi,raw,volt,I,tau,obs=data[window,j,:].T
        rows.append(dict(profile=prot['profile'],mode=prot['mode'],lag_ms=round(1000*prot['actuator']['lag_s']),
            joint=name,n=len(e),rmse_deg=np.sqrt(np.mean(e*e)),peak_error_deg=max(abs(e)),
            command_TV_V_s=abs(np.diff(volt)).sum()/20,peak_voltage_V=max(abs(volt)),
            peak_current_A=max(abs(I)),peak_command_Nm=max(abs(tau)),peak_observed_Nm=max(abs(obs)),
            torque_TV_Nm_s=abs(np.diff(tau)).sum()/20,voltage_clip_samples=int((abs(volt)>=12).sum()),
            outside_layer=int((abs(s)>=phi).sum()),min_k_V=min(k),max_k_V=max(k),
            min_phi=min(phi),max_phi=max(phi),peak_velocity_rad_s=max(abs(v))*np.pi/180.))
    report=dict(status='PASS',source_sha256=hashlib.sha256((folder/'samples.csv').read_bytes()).hexdigest(),
        controller='lle2026_dfsm/Direct',recorded_frames=25000,scored_frames=20000,
        commanded_joints=4,scored_duration_s=20,max_abs_reconstruction_errors=err)
    if check_only:
        saved=json.loads((folder/'verification.json').read_text())
        require(saved['source_sha256']==report['source_sha256'],'Raw data checksum mismatch')
        with (folder/'metrics.csv').open(newline='') as fp:
            previous=list(csv.DictReader(fp))
        require(len(previous)==4,'Metrics rows')
        for a,b in zip(rows,previous):
            for field, value in a.items():
                ok=value==b[field] if isinstance(value,str) else math.isclose(value,float(b[field]),abs_tol=1.e-8,rel_tol=1.e-9)
                require(ok,field+' differs')
    else:
        (folder/'verification.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        write_rows(folder/'metrics.csv',rows)
    print(f'{folder.name:27}  right hip / knee  {rows[0]["rmse_deg"]:.5f} / {rows[1]["rmse_deg"]:.5f} deg RMSE')
    return rows,data[window].copy()


def style(ax):
    ax.grid(axis='y',color='#DFE7E8',lw=.5)
    ax.tick_params(axis='both',labelsize=8,length=2.5)
    ax.set_axisbelow(True)
    ax.margins(x=0)


def trial_plot(folder,data,mode):
    fig,axs=plt.subplots(2,2,figsize=(9,4.8))
    time=np.arange(20000)*.001
    for j,title in enumerate(['Right hip','Right knee']):
        y=data[:,j,:]
        ax=axs[0,j]
        ax.set_title(title,loc='left',weight='bold',fontsize=10)
        ax.plot(time,y[:,6],color=teal,lw=1.35,label='Gazebo')
        ax.plot(time,y[:,2],color=ink,lw=.8,ls='--',label='Prescribed')
        ax.set_ylabel('Angle (deg)')
        ax=axs[1,j]
        ax.plot(time,y[:,9],color=orange,lw=1.)
        ax.set_ylabel('Error (deg)')
        ax.set_xlabel('Scored time (s)')
        for ax in axs[:,j]:
            style(ax)
            ax.set_xticks([0,5,10,15,20])
    axs[0,1].legend(loc='upper right',ncol=2,bbox_to_anchor=(1.02,1.26),frameon=False,fontsize=8)
    fig.suptitle('Direct effort control in Gazebo    /    '+mode,x=.08,ha='left',weight='bold',fontsize=12)
    fig.subplots_adjust(top=.83,bottom=.11,hspace=.34,wspace=.29,left=.085,right=.975)
    fig.savefig(folder/'tracking.png',dpi=240)
    plt.close(fig)


def journal(root,traces):
    fig=plt.figure(figsize=(7.1,2.58))
    for j,(key,label) in enumerate([('rig','Unloaded rig'),('mannequin','70 kg mannequin')]):
        trial=root/(key+'_dual_15')
        ax=fig.add_axes([.004+j*.281,.055,.274,.845])
        ax.imshow(plt.imread(trial/'gazebo.png'))
        ax.set_axis_off()
        ax.set_title('AB'[j]+'   '+label,fontsize=8.9,fontweight='bold',loc='left',pad=5)
        t=json.loads((trial/'frame.json').read_text())['scored_time_s']
        ax.text(.03,.955,f'{t:.3f} s',transform=ax.transAxes,fontsize=7.6,va='top',color=ink)
    ax=fig.add_axes([.643,.212,.337,.545])
    for key,color,ls,label in [('rig',teal,'-','Rig'),('mannequin',orange,'--','Mannequin')]:
        y=traces[key,'dual',15]
        ax.plot(np.arange(2500)*.001,y[:2500,1,9],color=color,ls=ls,lw=1.1,label=label)
    style(ax)
    ax.set_xlim(0,2.5)
    ax.set_xticks([0,.5,1,1.5,2,2.5])
    ax.set_xlabel('Time (s)',fontsize=8,labelpad=2)
    ax.set_ylabel('Error (deg)',fontsize=8,labelpad=2)
    ax.yaxis.set_major_locator(MaxNLocator(5))
    ax.legend(loc='lower left',bbox_to_anchor=(-.03,1.),ncol=2,frameon=False,handlelength=1.8,
              columnspacing=1.2,fontsize=7.6,handletextpad=.45,borderaxespad=.2)
    fig.text(.583,.922,'C   Right knee tracking error',weight='bold',fontsize=8.9)
    fig.savefig(root/'gazebo_direct.pdf',bbox_inches='tight',pad_inches=.03)
    fig.savefig(root/'gazebo_direct.png',dpi=250,bbox_inches='tight',pad_inches=.03)
    plt.close(fig)


def compare_plots(root,traces):
    fig,ax=plt.subplots(2,2,figsize=(9.0,5.7))
    for col,(case,title) in enumerate([('rig','Unloaded rig'),('mannequin','70 kg mannequin')]):
        y=traces[case,'dual',15]
        for j in [0,1]:
            p=ax[j,col]
            v=y[:2501,j,:]
            p.plot(v[:,1]/1e3,v[:,16],color=teal,lw=1.65,label='Torque command')
            p.plot(v[:,1]/1e3,v[:,17],color=orange,ls='--',lw=1.0,label='Gazebo net effort')
            style(p)
            p.set_xlabel('Time (s)')
            p.set_ylabel('Torque (N m)')
            p.set_title(title+'   /   right '+['hip','knee'][j],fontsize=10,weight='bold',loc='left')
    ax[0,0].legend(loc='lower left',bbox_to_anchor=(-.025,1.19),ncol=2,frameon=False)
    fig.subplots_adjust(left=.095,right=.98,top=.79,bottom=.10,hspace=.53,wspace=.30)
    fig.suptitle('Direct DFSM  /  effort during the first cycle at 15 ms',weight='bold',x=.094,ha='left')
    fig.savefig(root/'joint_effort.png',dpi=220)
    plt.close(fig)
    fig,axs=plt.subplots(2,2,figsize=(9,5.7))
    for col,lag in enumerate([15,25]):
        for row,j in enumerate([0,1]):
            p=axs[row,col]
            for mode,color,ls,label in [('fixed',orange,'-','Fixed SMC'),('dual',teal,'--','DFSM')]:
                v=traces['mannequin',mode,lag][:,j,:]
                p.plot(v[:,1]*1.,v[:,14],ls=ls,lw=1.2,color=color,label=label)
            style(p)
            p.set_ylabel('Drive command (V)')
            p.set_xlabel('Time (ms)')
            p.set_title(f'{lag} ms   /   right '+['hip','knee'][j],fontsize=10,weight='bold',loc='left')
    axs[0,0].legend(loc='lower left',bbox_to_anchor=(-.025,1.19),ncol=2,frameon=False)
    fig.subplots_adjust(left=.095,right=.98,top=.79,bottom=.10,hspace=.53,wspace=.30)
    fig.suptitle('Mannequin  /  dependence on the drive time constant',weight='bold',x=.094,ha='left')
    fig.savefig(root/'lag_check.png',dpi=220)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--check-only',action='store_true',help='Verify saved measurements without writing files')
    options=parser.parse_args()
    root=options.directory.resolve()
    if (root/'samples.csv').is_file():
        rows,trace=score(root,options.check_only)
        if not options.check_only: trial_plot(root,trace,root.name)
        return
    all_rows,traces=[],{}
    for profile in ['rig','mannequin']:
        for lag in [15,25]:
            for mode in ['dual','fixed']:
                folder=root/f'{profile}_{mode}_{lag}'
                rows,trace=score(folder,options.check_only)
                traces[profile,mode,lag]=trace
                all_rows.extend(rows)
                if not options.check_only: trial_plot(folder,trace,profile+'    '+mode+f'    {lag} ms')
    if options.check_only:
        print('PASS. Verified full effort traces and metrics for eight trials.')
        return
    write_rows(root/'metrics.csv',all_rows)
    if all((root/(p+'_dual_15')/'gazebo.png').is_file() for p in ['rig','mannequin']):
        journal(root,traces)
    compare_plots(root,traces)


if __name__=='__main__':
    main()
