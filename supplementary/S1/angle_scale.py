"""Post hoc angular scale check on the fixed grid. Simulation only.
This diagnostic changes a model hypothesis, not the units of the state.
It cannot recover the angular calibration of a physical encoder.
"""
import csv
import numpy as np
from threadpoolctl import threadpool_limits
import replicate as rep

def grid_check():
    with (rep.OUT/'training_grid.csv').open(encoding='utf8') as f:
        baseline=list(csv.DictReader(f))
    rows=[]
    summary=[]
    for joint in ('hip','knee'):
        original=rep.PARAM[joint]
        model,limit,coeff=original
        base=np.array([float(r['rmse_deg']) for r in baseline if r['joint']==joint])
        for scenario,scale in [('adopted',1.),('hypothetical_radian_gain',180/np.pi)]:
            # Set plant AND nominal compensation to the same new coefficient.
            adapted=(model[0]*scale,)+model[1:]
            try:
                rep.PARAM[joint]=(adapted,limit,coeff)
                data=rep.simulate(joint,'gait',True,[1],[('grid',k,p) for k,p in rep.GRID])
            finally:
                rep.PARAM[joint]=original
            err=np.array([r['rmse_deg'] for r in data])
            assert len(err)==551 and np.all(np.isfinite(err))
            if scenario=='adopted':
                np.testing.assert_allclose(err,base,atol=1e-10,rtol=0)
            passes=err<=limit
            best=int(np.argmin(err))
            for i,(k,p) in enumerate(rep.GRID):
                rows.append(dict(joint=joint,scenario=scenario,gain_V=k,layer_deg_s2=p,
                       rmse_deg=err[i],limit_deg=limit,passes=int(passes[i]),
                       clip_samples=data[i]['clip_samples']))
            result=dict(joint=joint,scenario=scenario,scale=scale,dc_deg_V=adapted[0]/adapted[-1],
                        min_RMSE_deg=err[best],limit_deg=limit,passing=int(passes.sum()),
                        grid_points=len(err),best_gain_V=rep.GRID[best,0],best_layer_deg_s2=rep.GRID[best,1],
                        positive_area_box=int(rep.largest(passes) is not None))
            summary.append(result)
            print(joint,scenario,'DC gain',result['dc_deg_V'],'minimum error',err[best],
                  'passes',result['passing'],'box',result['positive_area_box'],flush=True)
    rep.write_csv('angle_scale_grid',rows)
    rep.write_csv('angle_scale_summary',summary)

if __name__=='__main__':
    with threadpool_limits(limits=1):
        grid_check()
