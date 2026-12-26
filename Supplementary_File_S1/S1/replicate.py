"""Independent numerical replication for the Bayesian range selection manuscript.
Run with Python 3 from this directory. A zero seed here denotes zero noise.
Values in CSVs are in degrees, seconds and volts. See README for sources.
"""
import csv
from pathlib import Path
import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import Matern
from threadpoolctl import threadpool_limits

OUT = Path(__file__).resolve().parent
DT = .001
T = np.arange(20000) * DT
GAINS = np.arange(19) * .375 + 1.25
LAYERS = np.arange(29) * 25. + 200.
GRID = np.array([(k, p) for k in GAINS for p in LAYERS])
XY = (GRID - GRID.min(0)) / np.ptp(GRID,axis=0)
# Coefficients, gait amplitudes and thresholds are the original study inputs.
PARAM = {
    'hip': ((26.459, .002, .237, 1.607, 4.661), .0467794,
            (21.512, 19.001, -3.136, -2.851, -1.094, -.608, 1.993, -.468, -.123)),
    'knee': ((25.991, .002, .065, .566, 1.733), .0724734,
             (-23.336, 1.033, 24.393, 17.376, -5.320, 2.236, -5.523, 2.016, -.929))}
# Row = signal, column = filtered derivative. VL to VH are 0 to 4.
RULE_K = np.array([[4,4,3,2,1],[4,3,2,1,2],[3,2,0,2,3],[2,1,2,3,4],[1,2,3,4,4]])
RULE_P = np.array([[0,0,0,1,1],[1,1,1,2,2],[2,3,4,3,2],[2,2,1,1,1],[1,1,0,0,0]])
Y = np.linspace(0.,1.,101)
MF = (1 - np.abs(np.arange(5)[:,None]-4*Y)).clip(min=0)
W = np.ones(101)
W[[0,-1]] = .5

def write_csv(name, records):
    with open(OUT/(name+'.csv'), 'w', encoding='utf-8', newline='') as f:
        writer=csv.DictWriter(f, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)

def transition(b, a3, a2, a1, a0):
    # Augment the state with the held input.
    a = np.array([[0,1,0,0],[0,0,1,0],[-a0/a3,-a1/a3,-a2/a3,b/a3],[0,0,0,0]])
    return expm(a*DT)[:3]

def trajectory(joint, profile):
    r = np.zeros((len(T),4))
    if profile == 'gait':
        c = PARAM[joint][2]
        r[:,0] = c[0]
        for h in range(1,5):
            w = 2*np.pi*h/2.5
            z = (c[2*h-1]-1j*c[2*h])*np.exp(1j*w*T)
            for j in range(4):
                r[:,j] += ((1j*w)**j*z).real
    else:
        F = transition(1728.,1.,36.,432.,1728.)
        x = np.zeros(3)
        for n in range(-31415, len(T)):
            a = max(0.,10*np.sin(n*DT)) if joint=='hip' else min(0.,20*np.sin(n*DT+np.pi))
            if n>=0:
                r[n,:3] = x
                r[n,3] = 1728*(a-x[0])-432*x[1]-36*x[2]
            x = F[:,:3]@x + F[:,3]*a
    return r

def infer(u,v,rules):
    # Compute all cases in parallel. Combine rules of equal consequent first.
    a = np.maximum(0,1-np.abs(2*u.clip(-1,1)[:,None]-np.arange(-2,3)))
    b = np.maximum(0,1-np.abs(2*v.clip(-1,1)[:,None]-np.arange(-2,3)))
    fire = np.minimum(a[:,:,None],b[:,None,:]).reshape(len(u),25)
    heights = np.maximum.reduceat(fire[:,rules[0]],rules[1],axis=1)
    agg = np.minimum(heights[:,0,None],MF[0])
    for m in range(1,5):
        np.maximum(agg,np.minimum(heights[:,m,None],MF[m]),out=agg)
    return (agg @ (W*Y))/(agg @ W)

def group(rules):
    return np.argsort(rules.ravel()), np.r_[0,np.bincount(rules.ravel()).cumsum()[:-1]]

GROUP_K, GROUP_P = group(RULE_K), group(RULE_P)

def simulate(joint, profile, train, seeds, choices, bounds=None, save=False, waveforms=None, stress=None):
    """choices = (label, fixed gain or None, fixed thickness or None)."""
    model, _, _ = PARAM[joint]
    b,a3,a2,a1,a0=model
    A=transition(*model)
    r=trajectory(joint,profile) if waveforms is None else waveforms
    if train:
        c,dead,ta,tb,tc,td,f=.01,20,6,8,12,16,5
    else:
        c,dead,ta,tb,tc,td,f=.015,15,4,7,10,15,6
    pulse = .8*((T>=ta)&(T<tb)) + .3*np.sin(2*np.pi*f*T)*((T>=tc)&(T<td))
    noise=np.stack([np.random.default_rng(s).normal(size=(len(T),3)) if s else np.zeros((len(T),3))
                    for s in seeds],axis=1)*[.02,.5,10]
    ncase=len(choices)
    m=ncase*len(seeds)
    idx=np.repeat(np.arange(len(seeds)),ncase)
    k,p=np.tile(np.array([[g,l] for _,g,l in choices],float),(len(seeds),1)).T.copy()
    ki,pi=np.flatnonzero(np.isnan(k)),np.flatnonzero(np.isnan(p))
    if waveforms is None:
        x=np.broadcast_to(r[0,:3,None],(3,m)).copy()
    else:
        assert r.shape==(len(T),4,len(seeds))
        x=r[0,:3][:,idx].copy()
    multiplier=1.
    if stress is not None:
        assert not train and len(stress)==len(seeds)
        multiplier,c=np.array(stress).T[:,idx]
    sse,tv,clip,mx,mw,peak,outer,peakerr=np.zeros((8,m))
    lo,hi=np.full((2,m),np.inf),np.zeros((2,m))
    if save:
        trace=np.empty((len(T),9))
        dual=[i for i,v in enumerate(choices) if v[0]=='dual'][0]
    for t,(ref,dr,ddr,jerk) in enumerate(r):
        if waveforms is not None:
            ref,dr,ddr,jerk=r[t][:,idx]
        q,dq,ddq=x+noise[t,idx].T
        e,ed,edd=ref-q,dr-dq,ddr-ddq
        S=edd+50*ed+625*e
        if bounds is not None:
            if not t:
                sf,ef=S[ki].copy(),e[pi].copy()
            ds=50*(S[ki]-sf)
            de=50*(e[pi]-ef)
            sf+=DT*ds
            ef+=DT*de
            gl,gh,pl,ph=bounds
            k[ki]=gl+(gh-gl)*infer(.0512*S[ki],.0000256*ds,GROUP_K)
            p[pi]=pl+(ph-pl)*infer(50*e[pi],.05*de,GROUP_P)
        H=jerk+(a2*ddq+a1*dq+a0*q)/a3+50*edd+625*ed
        ratio=S/p
        u=a3/b*H+k*ratio.clip(-1,1)
        applied=u.clip(-12,12)
        w=pulse[t]-c*np.sign(x[1])*np.maximum(0,np.abs(x[1])-dead)
        if save:
            trace[t]=T[t],ref,x[0,0],x[0,dual],k[dual],p[dual],applied[0],applied[dual],w[dual]
        sse+=(ref-x[0])**2
        if t:
            tv+=np.abs(applied-prev)
        prev=applied
        clip+=np.abs(u)>=12
        peakerr=np.maximum(peakerr,np.abs(ref-x[0]))
        outer+=np.abs(ratio)>=1
        mx=np.maximum(mx,np.abs(ratio))
        mw=np.maximum(mw,np.abs(w))
        peak=np.maximum(peak,np.abs(u))
        lo=np.minimum(lo,[k,p])
        hi=np.maximum(hi,[k,p])
        x=A[:,:3]@x+A[:,3,None]*(multiplier*(applied+w))
    if save:
        np.savez_compressed(OUT/f'{joint}_{profile}.npz', trace=trace)
    return [dict(joint=joint,profile=profile,seed=seeds[idx[i]],controller=choices[i%ncase][0],
                 rmse_deg=np.sqrt(sse[i]/len(T)),tv_V_s=tv[i]/20,
                 peak_error_deg=peakerr[i],sat_pct=clip[i]/200,clip_samples=int(clip[i]),outer_samples=int(outer[i]),max_ratio=mx[i],
                 peak_load_V=mw[i],peak_command_V=peak[i],
                 k_min=lo[0,i],k_max=hi[0,i],phi_min=lo[1,i],phi_max=hi[1,i]) for i in range(m)]

def largest(mask):
    # Each pair of rows restricts the allowable columns to runs of True.
    Z=mask.reshape(len(GAINS),len(LAYERS))
    area, result = 0, None
    for left in range(len(GAINS)-1):
        cols=Z[left].copy()
        for right in range(left+1,len(GAINS)):
            cols &= Z[right]
            runs=np.flatnonzero(np.diff(np.pad(cols,1))).reshape(-1,2)
            for a,b in runs:
                size=(right-left)*(b-a-1)
                if size>area:
                    area,result=size,(GAINS[left],GAINS[right],LAYERS[a],LAYERS[b-1])
    return result

def inside(limits):
    a,b,c,d=limits
    k,p=GRID.T
    return (k>=a)&(k<=b)&(p>=c)&(p<=d)

def replay(scores):
    # Reveal only the chosen observations from the exhaustive log.
    order=[0,28,522,550,275]
    observed=np.zeros(len(GRID),bool)
    observed[order]=True
    gp=GaussianProcessRegressor(kernel=Matern(.25,nu=2.5),alpha=1e-8,
                                  optimizer=None,normalize_y=True)
    while len(order)<200:
        gp.fit(XY[observed],scores[observed])
        mu,sd=gp.predict(XY,return_std=True)
        L,U=mu-2*sd,mu+2*sd
        amb=(~observed)&(L<=1)&(U>1)
        box=largest(np.where(observed,scores<=1,U<=1))
        if np.any(amb) and (len(order)<100 or box is None):
            j=np.argmax(np.where(amb,2*sd-np.abs(mu-1),-np.inf))
        elif box is not None and np.any(inside(box)&~observed):
            zone=inside(box)
            mid=.5*(XY[zone].min(0)+XY[zone].max(0))
            j=np.argmin(np.where(zone&~observed,((XY-mid)**2).sum(1),np.inf))
        else:
            break
        observed[j]=True
        order.append(int(j))
    return order,largest(observed&(scores<=1))

def run():
    grid_data,performance,selection=[],[],[]
    for joint in PARAM:
        target=PARAM[joint][1]
        rows=simulate(joint,'gait',True,[1],[('grid',k,p) for k,p in GRID])
        score=np.array([z['rmse_deg'] for z in rows])/target
        order,bounds=replay(score)
        assert bounds==largest(score<=1)
        ranks={ix:j+1 for j,ix in enumerate(order)}
        for i,z in enumerate(rows):
            z.update(score=score[i],bo_order=ranks.get(i,''),selected=int(inside(bounds)[i]))
        grid_data.extend(rows)
        best=GRID[np.argmin(score)]
        d=simulate(joint,'gait',True,[1],[('dual',None,None)],bounds)[0]
        def mismatch(phi):
            fixed=simulate(joint,'gait',True,[1],[('match',8.,phi)])[0]
            return fixed['tv_V_s']-d['tv_V_s']
        root=brentq(mismatch,*bounds[2:],xtol=1e-10)
        gap=mismatch(root)
        assert abs(gap)<1e-6
        print(joint,len(order),bounds,'minimum error',best,'matched thickness',root,flush=True)
        for factor in (.9,1.,1.1):
            gl,gh,pl,ph=largest(score<=factor)
            selection.append(dict(joint=joint,ceiling_factor=factor,passing=int(np.sum(score<=factor)),
                     k_low=gl,k_high=gh,phi_low=pl,phi_high=ph,nominal_dual_train_tv=d['tv_V_s'],
                     nominal_matched_k=8.,nominal_matched_phi=root,nominal_match_residual=gap))
    write_csv('training_grid',grid_data)
    write_csv('selection',selection)
    stress_rows=[]
    for joint in PARAM:
        row=next(z for z in selection if z['joint']==joint and z['ceiling_factor']==1.)
        bounds=[row[v] for v in ('k_low','k_high','phi_low','phi_high')]
        modes=[('fixed',8.,200.),('gain',None,200.),('layer',8.,None),('dual',None,None)]
        alt=[('alt_fixed',4.65,425.),('alt_gain',None,425.),('alt_layer',4.65,None)]
        for profile in ['gait','rectified']:
            seeds=[7,0]+(list(range(100,120)) if profile=='gait' else [])
            performance.extend(simulate(joint,profile,False,seeds,modes,bounds,True))
            performance.extend(simulate(joint,profile,False,[7],alt,bounds))
        conditions=[(a,c) for a in (.8,1.,1.2) for c in (.0075,.015,.0225) for _ in range(5)]
        tests=simulate(joint,'gait',False,list(range(100,105))*9,modes,bounds,stress=conditions)
        for i,z in enumerate(tests):
            scale,resistance=conditions[i//len(modes)]
            stress_rows.append(dict(multiplier=scale,resistance=resistance,**z))
        print(joint,'development, synthetic and stress tests completed',flush=True)
    write_csv('evaluation',performance)
    write_csv('stress',stress_rows)

if __name__=='__main__':
    with threadpool_limits(limits=1):
        run()
