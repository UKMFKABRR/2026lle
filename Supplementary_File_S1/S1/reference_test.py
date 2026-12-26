"""Reproduce the evaluation on slow, comfortable and fast profiles from WBDS v6.
Pass WBDSascii.zip (or the extracted directory) and WBDSinfo.csv to refit.
Without arguments use the included derived inputs. See README for provenance.
"""
import io
import sys
import csv
from hashlib import sha256
from zipfile import ZipFile
from pathlib import Path
from contextlib import nullcontext
import numpy as np
from threadpoolctl import threadpool_limits
from replicate import simulate, T, OUT, PARAM, write_csv

CONDITIONS={'C':'comfortable','F':'fast','S':'slow'}

def read_records(path):
    with (ZipFile(path) if path.is_file() else nullcontext()) as z:
        for i in range(1,43):
            for code,profile in CONDITIONS.items():
                name=f'WBDS{i:02d}walkO{code}ang.txt'
                raw=z.read('51subjs/'+name) if z is not None else (path/name).read_bytes()
                d=np.genfromtxt(io.BytesIO(raw),delimiter='\t',names=True)
                np.testing.assert_array_equal(d['Time'],np.arange(101))
                yield name[:6],profile,np.c_[d['RHipAngleZ'],-d['RKneeAngleZ']],name,sha256(raw).hexdigest()

def fit(path,info):
    phase=2*np.pi*np.arange(100)/100
    basis=np.column_stack([np.ones_like(phase)]+[f(h*phase) for h in range(1,5)
                                             for f in (np.cos,np.sin)])
    records,checks,excluded=[],[],[]
    for pid,profile,angles,name,digest in read_records(path):
        status='evaluation'
        if pid=='WBDS01':
            status='development' if profile=='comfortable' else 'withheld'
        elif not np.isfinite(angles).all():
            status='nonfinite'
            excluded.append((pid,profile))
        checks.append(dict(file=name,sha256=digest,role=status))
        if status not in ('evaluation','development'):
            continue
        coefs=np.linalg.lstsq(basis,angles[:-1],rcond=None)[0]
        if status=='development':
            coefs=coefs.round(3)
        errors=np.sqrt(np.mean((angles[:-1]-basis@coefs)**2,axis=0))
        for j,joint in enumerate(PARAM):
            records.append(dict(source=pid,profile=profile,joint=joint,fit_rmse_deg=errors[j],
                         **{f'c{i}':float(c) for i,c in enumerate(coefs[:,j])}))
    assert excluded==[('WBDS15','fast'),('WBDS37','fast'),('WBDS42','slow')]
    assert len(records)==242
    checks.append(dict(file='WBDSinfo.csv',sha256=sha256(info.read_bytes()).hexdigest(),role='metadata'))
    people={}
    with info.open(encoding='utf-8-sig',newline='') as f:
        for row in csv.DictReader(f):
            i=int(row['Subject'])
            if 2<=i<=42:
                desc=tuple(row[key] for key in ('AgeGroup','Gender','Age','Height','Mass'))
                assert people.setdefault(i,desc)==desc
    assert len(people)==41
    groups=[dict(source=f'WBDS{i:02d}',age_group=people[i][0],gender=people[i][1]) for i in sorted(people)]
    stats=[]
    for k,name in enumerate(('years','height_cm','mass_kg'),2):
        vals=np.array([float(v[k]) for v in people.values()])
        stats.append(dict(variable=name,n=len(vals),mean=vals.mean(),sample_sd=vals.std(ddof=1),
                          minimum=vals.min(),maximum=vals.max()))
    write_csv('groups',groups)
    write_csv('demographics',stats)
    write_csv('fourier',records)
    write_csv('source_manifest',checks)

def reference_batch(C,period):
    out=np.zeros((len(T),4,len(C)))
    out[:,0]=C[:,0]
    for h in range(1,5):
        w=2*np.pi*h/period
        z=np.exp(1j*w*T[:,None])*(C[:,2*h-1]-1j*C[:,2*h])
        for j in range(4):
            out[:,j]+=((1j*w)**j*z).real
    return out

def run():
    with open(OUT/'fourier.csv') as f:
        records=list(csv.DictReader(f))
    with open(OUT/'selection.csv') as f:
        settings={z['joint']:z for z in csv.DictReader(f) if float(z['ceiling_factor'])==1.}
    results=[]
    for profile,period in [('comfortable',2.5),('comfortable',2.),('comfortable',3.),('slow',2.5),('fast',2.5)]:
        for joint in PARAM:
            rows=[z for z in records if z['joint']==joint and z['profile']==profile and z['source']!='WBDS01']
            assert len(rows)==dict(comfortable=41,slow=40,fast=39)[profile]
            C=np.array([[float(z[f'c{i}']) for i in range(9)] for z in rows])
            setting=settings[joint]
            bounds=[float(setting[v]) for v in ('k_low','k_high','phi_low','phi_high')]
            modes=[('fixed',8.,200.),('gain',None,200.),('layer',8.,None),('dual',None,None),
                   ('alt_fixed',4.65,425.),('alt_gain',None,425.),('alt_layer',4.65,None)]
            if profile=='comfortable' and period==2.5:
                modes.append(('matched',8.,float(setting['nominal_matched_phi'])))
            outcomes=simulate(joint,profile,False,[7]*len(rows),modes,bounds,waveforms=reference_batch(C,period))
            for i,z in enumerate(outcomes):
                pid=rows[i//len(modes)]['source']
                results.append(dict(source=pid,period_s=period,**z))
            print(joint,profile,period,len(results),'rows',flush=True)
    assert len(results)==2910
    write_csv('reference_test',results)

if __name__=='__main__':
    with threadpool_limits(limits=1):
        if len(sys.argv)>1:
            fit(Path(sys.argv[1]),Path(sys.argv[2]))
        run()
