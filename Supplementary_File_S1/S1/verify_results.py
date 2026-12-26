"""Check the main findings against trial-level files. No network access needed."""
from pathlib import Path
import csv
import json
from collections import Counter
import numpy as np

ROOT=Path(__file__).resolve().parent
def rows(name):
    with (ROOT/(name+'.csv')).open() as handle:
        return list(csv.DictReader(handle))

grid,evals,extra,stress,paired=[rows(n) for n in
        ['training_grid','evaluation','reference_test','stress','paired_effects']]
assert [len(x) for x in (grid,evals,extra,stress,paired)]==[1102,204,2910,360,12]
assert len(rows('fourier'))==242 and len(rows('groups'))==41
assert Counter(z['role'] for z in rows('source_manifest'))==dict(development=1,withheld=2,evaluation=120,metadata=1,nonfinite=3)
assert len(rows('condition_summary'))==116 and len(rows('group_effects'))==8
assert round(min(float(r['p_holm']) for r in rows('group_effects')),3)==.090
assert np.allclose([float(r['minimum_dz']) for r in rows('power')],[.448,.610],atol=.0005)
assert all(int(z['ties'])==0 and int(z['n'])==41 for z in paired)
np.testing.assert_allclose([float(z['sign_p_holm']) for z in paired],12*2/2**41,atol=1e-18)
# Direct comparison with the saved logs from the original sequential and grid runs.
for filename,adaptive in [('smc_bo_refined_200.json', True),('smc_full-grid_refined.json',False)]:
    log=json.loads((ROOT/filename).read_text(encoding='utf-8'))
    gaps=[]
    for joint in ['hip','knee']:
        g=[r for r in grid if r['joint']==joint]
        if adaptive:
            g=sorted([r for r in g if r['bo_order']],key=lambda r:int(r['bo_order']))
        else:
            g=sorted(g,key=lambda r:(float(r['k_min']),float(r['phi_min'])))
        trials=log[joint]['trials']
        assert len(g)==len(trials)
        for row,trial in zip(g,trials):
            assert (float(row['k_min']),float(row['phi_min']))==(trial['K'],trial['phi'])
            gaps.append(abs(float(row['rmse_deg'])-trial['metrics']['rmse_deg']))
    assert max(gaps)<1e-12
    print(filename, len(gaps),'ordered evaluations verified. Maximum RMSE discrepancy',max(gaps))
for joint,count,passed,nodes,root,benchmarks in [
    ('hip',160,186,100,274.074,[(24.06,-31.17),(-8.61,2.13),(-65.41,219.49)]),
    ('knee',126,89,49,242.915,[(15.77,-20.35),(-4.47,1.30),(-68.02,242.62)])]:
    g=[z for z in grid if z['joint']==joint]
    assert len(g)==551 and sum(float(z['score'])<=1 for z in g)==passed
    assert sorted(int(z['bo_order']) for z in g if z['bo_order'])==list(range(1,count+1))
    selected=[z for z in g if z['selected']=='1']
    assert len(selected)==nodes
    assert all(z['bo_order'] and float(z['score'])<=1 for z in selected)
    ratios=[[float(z['k_min'])/float(z['phi_min']) for z in g if (float(z['score'])<=1)==ok]
            for ok in (True,False)]
    assert min(ratios[0])>max(ratios[1])
    sel=next(z for z in rows('selection') if z['joint']==joint and float(z['ceiling_factor'])==1)
    assert round(float(sel['nominal_matched_phi']),3)==root
    assert abs(float(sel['nominal_match_residual']))<1e-6
    group={(z['source'],z['controller']):z for z in extra if z['joint']==joint
           and z['profile']=='comfortable' and float(z['period_s'])==2.5}
    ids=sorted(set(i for i,c in group))
    assert len(ids)==41 and 'WBDS01' not in ids
    for base,target in zip(('fixed','matched','alt_fixed'),benchmarks):
        for metric,expected in zip(('rmse_deg','tv_V_s'),target):
            x,y=(np.array([float(group[i,k][metric]) for i in ids]) for k in (base,'dual'))
            pct=100*(y.mean()/x.mean()-1)
            assert np.all((y-x)*expected>0) and round(float(pct),2)==expected
            z=next(r for r in paired if r['joint']==joint and r['metric']==metric and r['comparator']==base)
            np.testing.assert_allclose([pct,(y-x).mean()],[float(z['change_pct']),float(z['difference'])])
    for profile in ['gait','rectified']:
        sel=[z for z in evals if z['joint']==joint and z['profile']==profile]
        a=np.load(ROOT/f'{joint}_{profile}.npz',allow_pickle=False)['trace']
        assert a.shape==(20000,9)
        for name,angle,voltage in [('fixed',2,6),('dual',3,7)]:
            z=next(z for z in sel if z['seed']=='7' and z['controller']==name)
            np.testing.assert_allclose(np.sqrt(np.mean((a[:,1]-a[:,angle])**2)),float(z['rmse_deg']))
            np.testing.assert_allclose(np.sum(np.abs(np.diff(a[:,voltage])))/20,float(z['tv_V_s']))
    middle=[z for z in stress if z['joint']==joint and float(z['multiplier'])==1 and float(z['resistance'])==.015]
    assert len(middle)==20
    for z in middle:
        w=next(a for a in evals if a['profile']=='gait' and a['joint']==joint and
               a['seed']==z['seed'] and a['controller']==z['controller'])
        np.testing.assert_allclose(float(w['rmse_deg']),float(z['rmse_deg']))
case=next(z for z in extra if z['source']=='WBDS26' and z['profile']=='comfortable'
          and z['controller']=='dual' and z['joint']=='hip' and float(z['period_s'])==2)
assert int(case['clip_samples'])==2522 and round(float(case['rmse_deg']),5)==.31631
print('Passed grid, comparator, paired statistics, stress, trace and timing checks.')

worked=rows('worked_sample')
assert len(worked)==2
for row in worked:
    array=np.load(ROOT/(row['joint']+'_gait.npz'),allow_pickle=False)['trace']
    np.testing.assert_allclose(array[10250,[0,4,5]], [float(row[k]) for k in ['time_s','k_u_V','phi_deg_s2']],atol=1e-10,rtol=0)
assert len(list(ROOT.glob('*.pdf')))>=11
print('The worked example agrees with the recorded controller outputs.')

for joint,passes,minimum in [('hip',186,0.19),('knee',89,0.42)]:
    records=[r for r in rows('angle_scale_grid') if r['joint']==joint]
    base=[r for r in records if r['scenario']=='adopted']
    alt=[r for r in records if r['scenario']=='hypothetical_radian_gain']
    check=[r for r in rows('angle_scale_reference') if r['joint']==joint]
    assert len(base)==len(alt)==len(check)==551
    assert sum(int(z['passes']) for z in base)==passes
    for run in [alt,check]:
        assert len(set((float(z['gain_V']),float(z['layer_deg_s2'])) for z in run))==551
        assert all(float(z['rmse_deg'])>float(z['limit_deg']) and int(z['passes'])==0 for z in run)
        assert round(min(float(z['rmse_deg']) for z in run),2)==minimum
print('Both angle-scale checks passed.')
