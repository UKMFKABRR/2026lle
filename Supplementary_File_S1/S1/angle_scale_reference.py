"""Optional second implementation of the post hoc gain diagnostic.
Run with the original code directory as the single command-line argument.
The directory must contain tune_hip_knee_smc.py and bo_range_tuner.py.
This imports and runs Python from that directory. Use the trusted study code.
"""
import sys
from pathlib import Path
import math
from threadpoolctl import threadpool_limits
import replicate as rep

def check_source():
    if len(sys.argv)!=2:
        raise SystemExit('Usage: python angle_scale_reference.py DIRECTORY_OF_ORIGINAL_CODE')
    src=Path(sys.argv[1]).resolve()
    if not (src/'tune_hip_knee_smc.py').is_file():
        raise FileNotFoundError('Missing original simulator in supplied directory')
    sys.path.insert(0,str(src))
    import tune_hip_knee_smc as ref
    rows=[]
    for joint in ('hip','knee'):
        b,den=ref.PLANTS[joint]
        assert (b,)+tuple(den)==rep.PARAM[joint][0]
        limit=rep.PARAM[joint][1]
        try:
            ref.PLANTS[joint]=(b*(180/math.pi),den)
            sim=ref.JointTrial(joint,training=True)
            for k,p in rep.GRID:
                e=sim.evaluate(float(k),float(p))['rmse_deg']
                assert math.isfinite(e)
                rows.append(dict(joint=joint,gain_V=k,layer_deg_s2=p,rmse_deg=e,limit_deg=limit,passes=int(e<=limit)))
        finally:
            ref.PLANTS[joint]=(b,den)
        sub=[z for z in rows if z['joint']==joint]
        print(joint,len(sub),sum(z['passes'] for z in sub),'passing. Minimum RMSE',min(z['rmse_deg'] for z in sub))
    rep.write_csv('angle_scale_reference',rows)

if __name__=='__main__':
    with threadpool_limits(limits=1):
        check_source()
