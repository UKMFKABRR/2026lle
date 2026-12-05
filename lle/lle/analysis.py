"""Gait data logging format and analysis (NumPy only, no ROS dependency).

CSV format (one row per /joint_states sample, simulation time):

    time_s, phase_r, phase_l, cycle, envelope, walking,
    <dof>_<side>_angle_deg, <dof>_<side>_ref_angle_deg,
    <dof>_<side>_vel_dps,   <dof>_<side>_ref_vel_dps,
    <dof>_<side>_torque_Nm  (for dof in hip, knee, ankle and side in r, l)

Angles, velocities and torques are expressed in the ANATOMICAL convention:
hip flexion, knee flexion and ankle dorsiflexion are positive; torque has the
same sign as the angle it would increase. A JSON sidecar (same name, .json)
stores the gait parameters, joint sign mapping, software versions and notes.
"""
from __future__ import annotations

import csv
import json
import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

_trapz = getattr(np, "trapezoid", None) or np.trapz  # NumPy >= 2.0 renamed trapz

from . import DOFS

SIDES = ('r', 'l')
QUANTITIES = {
    'angle': ('angle_deg', 'Angle (deg)'),
    'velocity': ('vel_dps', 'Angular velocity (deg/s)'),
    'torque': ('torque_Nm', 'Joint torque (N m)'),
    'power': (None, 'Joint power (W)'),
}
DOF_LABEL = {'hip': 'Hip flexion(+)/extension(-)',
             'knee': 'Knee flexion(+)/extension(-)',
             'ankle': 'Ankle dorsiflexion(+)/plantarflexion(-)'}


def column(dof: str, side: str, what: str) -> str:
    return f'{dof}_{side}_{what}'


def csv_header() -> List[str]:
    cols = ['time_s', 'phase_r', 'phase_l', 'cycle', 'envelope', 'walking']
    for side in SIDES:
        for dof in DOFS:
            for what in ('angle_deg', 'ref_angle_deg', 'vel_dps', 'ref_vel_dps', 'torque_Nm'):
                cols.append(column(dof, side, what))
    return cols


@dataclass
class GaitData:
    columns: Dict[str, np.ndarray]
    meta: dict = field(default_factory=dict)

    def __getitem__(self, key: str) -> np.ndarray:
        return self.columns[key]

    def __contains__(self, key: str) -> bool:
        return key in self.columns

    @property
    def t(self) -> np.ndarray:
        return self.columns['time_s']

    def __len__(self) -> int:
        return len(self.t)

    def signal(self, dof: str, side: str, quantity: str, reference: bool = False) -> Optional[np.ndarray]:
        """Signal in physical units; ``quantity`` in angle|velocity|torque|power."""
        if quantity == 'power':
            if reference:
                return None
            tau = self.columns[column(dof, side, 'torque_Nm')]
            w = np.deg2rad(self.columns[column(dof, side, 'vel_dps')])
            return tau * w
        suffix = QUANTITIES[quantity][0]
        if reference:
            if quantity == 'torque':
                return None
            suffix = 'ref_' + suffix
        return self.columns.get(column(dof, side, suffix))


def load_csv(path: str) -> GaitData:
    with open(path, newline='') as fh:
        reader = csv.reader(fh)
        header = next(reader)
        rows = [r for r in reader if r]
    arr = np.array(rows, dtype=float) if rows else np.zeros((0, len(header)))
    cols = {h: arr[:, i] for i, h in enumerate(header)}
    meta = {}
    side = os.path.splitext(path)[0] + '.json'
    if os.path.exists(side):
        with open(side) as fh:
            meta = json.load(fh)
    return GaitData(cols, meta)


def from_rows(rows: List[List[float]], meta: Optional[dict] = None) -> GaitData:
    header = csv_header()
    arr = np.array(rows, dtype=float) if rows else np.zeros((0, len(header)))
    return GaitData({h: arr[:, i] for i, h in enumerate(header)}, meta or {})


# ---------------------------------------------------------------------------
# Cycle segmentation and time normalisation
# ---------------------------------------------------------------------------
def cycle_bounds(phase: np.ndarray, envelope: Optional[np.ndarray] = None,
                 steady_threshold: float = 0.999) -> List[tuple]:
    """Index ranges [start, stop) of complete gait cycles of one leg.

    A cycle starts where the leg's phase wraps from ~1 to ~0 (initial contact).
    With ``envelope`` given, only cycles fully in steady state (envelope above
    ``steady_threshold``, i.e. not during start/stop fades) are returned.
    """
    if len(phase) < 3:
        return []
    wraps = np.where(np.diff(phase) < -0.5)[0] + 1
    out = []
    for a, b in zip(wraps[:-1], wraps[1:]):
        if b - a < 5:
            continue
        if envelope is not None and np.min(envelope[a:b]) < steady_threshold:
            continue
        out.append((int(a), int(b)))
    return out


def normalise_cycles(signal: np.ndarray, phase: np.ndarray, bounds: List[tuple],
                     n_points: int = 101) -> np.ndarray:
    """Resample each cycle to ``n_points`` samples over 0..100 % of the gait cycle.

    Uses the commanded gait phase as the time base, so 0 % is exactly the
    commanded initial contact. Returns array (n_cycles, n_points).
    """
    grid = np.linspace(0.0, 1.0, n_points)
    out = []
    for a, b in bounds:
        # include the first sample of the next cycle to close the interval at 100 %
        stop = min(b + 1, len(phase))
        p = phase[a:stop].copy()
        if stop == b + 1:
            p[-1] += 1.0
        y = signal[a:stop]
        order = np.argsort(p)
        out.append(np.interp(grid, p[order], y[order]))
    return np.array(out) if out else np.zeros((0, n_points))


def phase_of(data: GaitData, side: str) -> np.ndarray:
    return data['phase_' + side]


def cycles(data: GaitData, dof: str, side: str, quantity: str, reference: bool = False,
           steady_only: bool = True, n_points: int = 101) -> np.ndarray:
    sig = data.signal(dof, side, quantity, reference)
    if sig is None:
        return np.zeros((0, n_points))
    ph = phase_of(data, side)
    env = data['envelope'] if steady_only else None
    return normalise_cycles(sig, ph, cycle_bounds(ph, env), n_points)


# ---------------------------------------------------------------------------
# Metrics
# ---------------------------------------------------------------------------
def rmse(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.sqrt(np.mean((np.asarray(a) - np.asarray(b)) ** 2))) if len(a) else math.nan


def _mean_sd(values) -> tuple:
    v = np.asarray(values, dtype=float)
    if v.size == 0:
        return math.nan, math.nan
    return float(np.mean(v)), float(np.std(v, ddof=1)) if v.size > 1 else 0.0


def gait_metrics(data: GaitData, steady_only: bool = True) -> List[dict]:
    """Per-joint summary metrics over complete (steady-state) cycles.

    Reported per joint: number of cycles, stride time, range of motion, peak
    flexion/extension, tracking RMSE, normalised RMSE (% of reference ROM), max
    absolute error, Pearson correlation (actual vs reference), peak velocity,
    peak absolute torque, RMS torque, peak absolute power, positive / negative /
    net mechanical work per cycle. Values are mean and SD across cycles.
    """
    rows = []
    t = data.t
    for side in SIDES:
        ph = phase_of(data, side)
        bounds = cycle_bounds(ph, data['envelope'] if steady_only else None)
        stride = [t[b] - t[a] for a, b in bounds if b < len(t)]
        for dof in DOFS:
            q = data.signal(dof, side, 'angle')
            qr = data.signal(dof, side, 'angle', reference=True)
            dq = data.signal(dof, side, 'velocity')
            tau = data.signal(dof, side, 'torque')
            pw = data.signal(dof, side, 'power')
            m = {'joint': f'{dof}_{side}', 'side': 'right' if side == 'r' else 'left',
                 'dof': dof, 'n_cycles': len(bounds)}
            m['stride_time_s_mean'], m['stride_time_s_sd'] = _mean_sd(stride)
            per = {k: [] for k in ('rom', 'peak_flex', 'peak_ext', 'rmse', 'nrmse', 'max_err',
                                   'r', 'peak_vel', 'peak_tau', 'rms_tau', 'peak_pow',
                                   'w_pos', 'w_neg', 'w_net')}
            for a, b in bounds:
                sl = slice(a, b)
                qa, qra = q[sl], qr[sl]
                per['rom'].append(np.ptp(qa))
                per['peak_flex'].append(np.max(qa))
                per['peak_ext'].append(np.min(qa))
                e = qa - qra
                per['rmse'].append(rmse(qa, qra))
                ref_rom = np.ptp(qra)
                per['nrmse'].append(100.0 * per['rmse'][-1] / ref_rom if ref_rom > 1e-9 else math.nan)
                per['max_err'].append(np.max(np.abs(e)))
                if np.std(qa) > 1e-12 and np.std(qra) > 1e-12:
                    per['r'].append(np.corrcoef(qa, qra)[0, 1])
                per['peak_vel'].append(np.max(np.abs(dq[sl])))
                per['peak_tau'].append(np.max(np.abs(tau[sl])))
                per['rms_tau'].append(np.sqrt(np.mean(tau[sl] ** 2)))
                per['peak_pow'].append(np.max(np.abs(pw[sl])))
                tt = t[sl]
                p = pw[sl]
                per['w_pos'].append(_trapz(np.clip(p, 0, None), tt))
                per['w_neg'].append(_trapz(np.clip(p, None, 0), tt))
                per['w_net'].append(_trapz(p, tt))
            names = {'rom': 'rom_deg', 'peak_flex': 'peak_pos_deg', 'peak_ext': 'peak_neg_deg',
                     'rmse': 'rmse_deg', 'nrmse': 'nrmse_pct', 'max_err': 'max_abs_error_deg',
                     'r': 'pearson_r', 'peak_vel': 'peak_abs_vel_dps', 'peak_tau': 'peak_abs_torque_Nm',
                     'rms_tau': 'rms_torque_Nm', 'peak_pow': 'peak_abs_power_W',
                     'w_pos': 'positive_work_J', 'w_neg': 'negative_work_J', 'w_net': 'net_work_J'}
            for k, n in names.items():
                m[n + '_mean'], m[n + '_sd'] = _mean_sd(per[k])
            rows.append(m)
    return rows


def write_metrics_csv(rows: List[dict], path: str) -> None:
    if not rows:
        return
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f'{v:.6g}' if isinstance(v, float) else v) for k, v in r.items()})
