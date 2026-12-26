"""Map the 1 kHz angular model to a six-joint Hermite trajectory and score its replay."""
import csv
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicHermiteSpline

from .model import NAMES, SAMPLES, DT


JOINTS = ('j_hip_r', 'j_knee_r', 'j_foot_r', 'j_hip_l', 'j_knee_l', 'j_foot_l')
CHANNELS = [JOINTS.index(name) for name in NAMES]
DURATION = SAMPLES * DT
RAMP = 1.0
KNOT_MS = 10


class Track:
    """The numerical plant closes its own feedback loop. This class exports angles only."""
    def __init__(self, trace):
        if trace.shape != (SAMPLES, 4, 5) or not np.isfinite(trace).all():
            raise ValueError('Expected finite 20 s trajectory of four model joints')
        self.trace = trace
        q = np.zeros((SAMPLES + 1, 6))
        q[:-1, CHANNELS] = np.deg2rad(trace[:, :, 0])
        # One extra endpoint only, extrapolated 1 ms to join the return to rest.
        q[-1] = 2*q[-2]-q[-3]
        v = np.gradient(q, DT, axis=0)
        knots = np.arange(0, SAMPLES+1, KNOT_MS)
        self.seconds = np.r_[-RAMP, knots*DT, DURATION+RAMP]
        self.q = np.vstack([np.zeros(6), q[knots], np.zeros(6)])
        self.v = np.vstack([np.zeros(6), v[knots], np.zeros(6)])
        self.f = CubicHermiteSpline(self.seconds, self.q, self.v, axis=0)
        grid = np.arange(-1000, SAMPLES+1001, dtype=float)*DT
        if np.any(np.abs(self.f(grid)) > [2.5,2.5,1.,2.5,2.5,1.]):
            raise ValueError('Target outside the six joint limits of the LLE rig')

    def desired(self, seconds):
        t = np.clip(seconds, self.seconds[0], self.seconds[-1])
        return self.f(t), self.f(t, 1)


def unpack(names, position, effort):
    if len(position) != len(names) or len(set(names)) != len(names):
        return None
    where = {name:i for i,name in enumerate(names)}
    if any(j not in where for j in JOINTS):
        return None
    q = [position[where[j]] for j in JOINTS]
    if not np.isfinite(q).all():
        return None
    tau = ([effort[where[j]] for j in JOINTS]
           if len(effort)==len(names) else [float('nan')]*len(JOINTS))
    return q, tau


def write_trial(directory, track, records, metadata):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    # A repeated session never replaces an earlier result.
    out = directory
    suffix = 1
    while (out/'gazebo.csv').exists() or (out/'summary.json').exists():
        suffix += 1
        out = directory / f'trial_{suffix:03d}'
        out.mkdir(exist_ok=True)
    if not records:
        raise RuntimeError('No JointState samples received inside the scoring window')
    t = np.asarray([row[0] for row in records])
    if t[0] < 0. or t[-1] >= DURATION or np.any(np.diff(t) <= 0.):
        raise ValueError('Invalid simulation timestamps')
    actual = np.asarray([row[1] for row in records])
    tau = np.asarray([row[2] for row in records])
    target = track.f(t)
    err = np.rad2deg(target-actual)
    if not (np.isfinite(actual).all() and np.isfinite(target).all()):
        raise ValueError('Non-finite angle in the measured trajectory')
    summary = dict(metadata)
    summary.update(
        sample_count=int(t.size), start_s=float(t[0]), end_s=float(t[-1]),
        max_gap_s=float(np.diff(t).max()) if t.size>1 else None,
        rmse_deg=dict(zip(JOINTS, np.sqrt(np.mean(err**2, axis=0)).tolist())),
        peak_error_deg=dict(zip(JOINTS, np.max(np.abs(err), axis=0).tolist())),
        span_deg=dict(zip(JOINTS,np.ptp(np.rad2deg(actual),axis=0).tolist())),
        signal='10 ms cubic trajectory minus measured Gazebo joint position, at state stamps',
        simulation='UKM Gazebo Fortress effort PID following DFSM model angles',
        controller_period_ms=2, model_period_ms=1, ramp_excluded_s=RAMP,
        source_commit='5c06bcadbe0b953e49e5a38ac0891307d6c12eb0')
    summary['complete'] = bool(t.size>1000 and t[0]<.1 and t[-1]>19.9
                               and summary['max_gap_s']<.1
                               and all(summary['span_deg'][j]>1. for j in NAMES))
    with (out/'gazebo.csv').open('w', newline='',encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['time_s']+[f'{j}_{suffix}' for j in JOINTS
                                    for suffix in ('target_rad','actual_rad','effort_nm')])
        matrix = np.stack((target,actual,tau), axis=2).reshape(len(t),-1)
        writer.writerows(np.column_stack((t,matrix)))
    (out/'summary.json').write_text(json.dumps(summary, indent=2,allow_nan=False)+'\n',
                                    encoding='utf-8')
    return out, summary
