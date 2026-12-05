"""Gait trajectory generation for the LLE (pure Python/NumPy, no ROS dependency).

Conventions
-----------
* Gait phase ``phi`` in [0, 1) is the fraction of the RIGHT-leg gait cycle, with
  ``phi = 0`` at right initial contact (heel strike). The left leg runs half a
  cycle behind (``phi_left = phi + 0.5``), i.e. a symmetric gait.
* Patterns return *anatomical* angles in radians:
  hip flexion (+), knee flexion (+), ankle dorsiflexion (+).
* :func:`anatomical_to_joint` maps them to URDF joint coordinates using the
  per-DOF signs ``joint_sign`` (for the LLE model: hip +1, knee -1, ankle +1, i.e.
  all joints rotate about +x and +y is forward).
"""
from __future__ import annotations

import csv
import math
from dataclasses import dataclass, field, asdict
from typing import Dict, Tuple

import numpy as np
from scipy.interpolate import CubicSpline

from . import JOINTS, DOFS, DOF_JOINT

# ---------------------------------------------------------------------------
# Normative sagittal-plane profile (healthy adult, level walking).
# Key points (% gait cycle, degrees) describe the characteristic events of the
# averaged curves reported in the clinical gait literature (e.g. Winter, 2009,
# "Biomechanics and Motor Control of Human Movement"; Perry & Burnfield, 2010,
# "Gait Analysis: Normal and Pathological Function"). They are smoothed with a
# periodic cubic spline. This is an approximation of the normative shape, NOT a
# digitised data set: for a publication, load your own reference data with the
# 'csv' pattern and cite its source.
# ---------------------------------------------------------------------------
NORMATIVE_KEYPOINTS_DEG: Dict[str, Tuple[Tuple[float, float], ...]] = {
    # peak extension ~-10 deg at ~50 %, peak flexion ~+32 deg at ~85 %
    'hip': ((0, 30), (10, 27), (30, 10), (50, -10), (62, -2), (75, 20), (87, 32), (100, 30)),
    # loading-response flexion ~18 deg at 15 %, swing peak ~62 deg at ~72 %
    'knee': ((0, 3), (15, 18), (40, 4), (60, 38), (72, 62), (87, 30), (97, 2), (100, 3)),
    # plantarflexion after IC, dorsiflexion ~10 deg at ~48 %, push-off ~-18 deg at ~62 %
    'ankle': ((0, 0), (7, -6), (30, 5), (48, 10), (62, -18), (75, -2), (87, 2), (100, 0)),
}

DEFAULT_JOINT_SIGN = {'hip': 1.0, 'knee': -1.0, 'ankle': 1.0}
LEG_LENGTH_M = 0.41 + 0.403  # hip->knee + knee->ankle of the LLE model


def _periodic_spline(points: Tuple[Tuple[float, float], ...]) -> CubicSpline:
    x = np.array([p[0] for p in points], dtype=float) / 100.0
    y = np.deg2rad(np.array([p[1] for p in points], dtype=float))
    if not math.isclose(y[0], y[-1]):
        raise ValueError('periodic profile must start and end at the same value')
    return CubicSpline(x, y, bc_type='periodic')


@dataclass
class GaitParams:
    """User-facing gait parameters (units in the field names / comments)."""
    pattern: str = 'normative'          # 'normative' | 'sine' (ROS 1 CPG) | 'csv'
    cycle_period: float = 2.0           # s, duration of one stride (gait cycle)
    step_length: float = 0.40           # m, desired step length (half a stride)
    reference_step_length: float = 0.40  # m, step length the unscaled pattern represents
    hip_gain: float = 1.0               # extra multiplier on hip excursion
    knee_gain: float = 1.0
    ankle_gain: float = 1.0
    hip_offset_deg: float = 0.0         # constant offset added to the anatomical angle
    knee_offset_deg: float = 0.0
    ankle_offset_deg: float = 0.0
    ramp_cycles: float = 1.0            # cycles to fade the pattern in/out at start/stop
    csv_file: str = ''                  # for pattern == 'csv'
    joint_sign: Dict[str, float] = field(default_factory=lambda: dict(DEFAULT_JOINT_SIGN))

    @property
    def stride_length(self) -> float:
        return 2.0 * self.step_length

    @property
    def cadence(self) -> float:
        """steps / min"""
        return 120.0 / self.cycle_period

    @property
    def walking_speed(self) -> float:
        """m/s equivalent (stride length / stride time) for a ground-walking user."""
        return self.stride_length / self.cycle_period

    def amplitude_scale(self) -> float:
        """Scale of the hip excursion that yields ``step_length``.

        Step length for a leg of length l with symmetric hip excursion theta is
        approximately 2 l sin(theta), so the excursion scales with
        asin(L / 2l) / asin(L_ref / 2l).
        """
        l2 = 2.0 * LEG_LENGTH_M
        s = min(max(self.step_length, 0.0), 0.95 * l2)
        r = min(max(self.reference_step_length, 1e-3), 0.95 * l2)
        return math.asin(s / l2) / math.asin(r / l2)

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(stride_length=self.stride_length, cadence=self.cadence,
                 walking_speed=self.walking_speed)
        return d


class GaitPattern:
    """Periodic anatomical profile for hip/knee/ankle of one leg."""

    def __init__(self, splines: Dict[str, CubicSpline], name: str):
        self.splines = splines
        self.name = name

    def __call__(self, phi: np.ndarray | float, dof: str, derivative: int = 0):
        """Anatomical angle (rad) or its derivative w.r.t. phase (rad / cycle)."""
        phi = np.mod(phi, 1.0)
        return self.splines[dof](phi, derivative)

    # -- factories -----------------------------------------------------------
    @classmethod
    def normative(cls) -> 'GaitPattern':
        return cls({d: _periodic_spline(NORMATIVE_KEYPOINTS_DEG[d]) for d in DOFS}, 'normative')

    @classmethod
    def legacy_sine(cls, amplitude_rad: float = 0.5, n: int = 201) -> 'GaitPattern':
        """The ROS 1 ``walker.py`` CPG: each leg swings during one half cycle with
        hip = A sin(pi x), knee = 2A sin(pi x), ankle = -A sin(pi x) and rests during
        the other half (x in [0, 1] is the position within the half cycle)."""
        phi = np.linspace(0.0, 1.0, n)
        swing = np.where(phi < 0.5, np.sin(np.pi * np.clip(2 * phi, 0, 1)), 0.0)
        # shift so that phi = 0 is the start of stance of this leg (swing in 2nd half)
        swing = np.roll(swing, (n - 1) // 2)
        swing[-1] = swing[0]
        prof = {'hip': amplitude_rad * swing, 'knee': 2 * amplitude_rad * swing,
                'ankle': -amplitude_rad * swing}
        return cls({d: CubicSpline(phi, prof[d], bc_type='periodic') for d in DOFS}, 'sine')

    @classmethod
    def from_csv(cls, path: str) -> 'GaitPattern':
        """CSV with header ``gait_cycle_pct,hip_deg,knee_deg,ankle_deg`` (0..100).

        Angles are anatomical (flexion/dorsiflexion positive). If the last row is
        not at 100 %, the first row is appended at 100 % to close the cycle.
        """
        rows = []
        with open(path, newline='') as fh:
            for r in csv.DictReader(fh):
                rows.append((float(r['gait_cycle_pct']), float(r['hip_deg']),
                             float(r['knee_deg']), float(r['ankle_deg'])))
        rows.sort()
        if len(rows) < 4:
            raise ValueError('need at least 4 rows in gait CSV')
        if rows[0][0] != 0.0:
            raise ValueError('gait CSV must start at 0 %')
        if rows[-1][0] < 100.0:
            rows.append((100.0,) + rows[0][1:])
        else:
            rows[-1] = (100.0,) + rows[0][1:]
        a = np.array(rows)
        x = a[:, 0] / 100.0
        return cls({d: CubicSpline(x, np.deg2rad(a[:, i + 1]), bc_type='periodic')
                    for i, d in enumerate(DOFS)}, 'csv')


def make_pattern(params: GaitParams) -> GaitPattern:
    if params.pattern == 'normative':
        return GaitPattern.normative()
    if params.pattern == 'sine':
        return GaitPattern.legacy_sine()
    if params.pattern == 'csv':
        return GaitPattern.from_csv(params.csv_file)
    raise ValueError(f'unknown gait pattern {params.pattern!r}')


def smoothstep(x: float) -> float:
    """C1 ramp 0->1 on [0, 1] (raised cosine)."""
    x = min(max(x, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * x)


def anatomical_targets(pattern: GaitPattern, params: GaitParams, phi: float,
                       envelope: float = 1.0, phi_rate: float = 0.0,
                       envelope_rate: float = 0.0) -> Tuple[Dict[str, float], Dict[str, float]]:
    """Anatomical angle and angular velocity (rad, rad/s) for each DOF and side.

    ``envelope`` in [0, 1] fades the excursion around the standing posture (used
    for smooth start/stop); ``phi_rate`` = 1 / cycle_period (cycles/s).
    Returns two dicts keyed by URDF joint name.
    """
    gains = {'hip': params.hip_gain * params.amplitude_scale(),
             'knee': params.knee_gain * (params.amplitude_scale() if params.pattern == 'sine' else 1.0),
             'ankle': params.ankle_gain}
    offsets = {'hip': math.radians(params.hip_offset_deg),
               'knee': math.radians(params.knee_offset_deg),
               'ankle': math.radians(params.ankle_offset_deg)}
    pos, vel = {}, {}
    for side, shift in (('r', 0.0), ('l', 0.5)):
        p = phi + shift
        for dof in DOFS:
            j = DOF_JOINT[(dof, side)]
            # Excursion about the pattern value at standing (phase-independent zero)
            q = float(pattern(p, dof)) * gains[dof]
            dq = float(pattern(p, dof, 1)) * gains[dof] * phi_rate
            pos[j] = envelope * q + offsets[dof]
            vel[j] = envelope * dq + envelope_rate * q
    return pos, vel


def anatomical_to_joint(values: Dict[str, float], joint_sign: Dict[str, float]) -> Dict[str, float]:
    out = {}
    for (dof, side), j in DOF_JOINT.items():
        out[j] = joint_sign[dof] * values[j]
    return out


def joint_to_anatomical(values: Dict[str, float], joint_sign: Dict[str, float]) -> Dict[str, float]:
    # signs are +-1, so the map is its own inverse
    return anatomical_to_joint(values, joint_sign)


class GaitClock:
    """Integrates gait phase and the start/stop envelope.

    Changing the cycle period never makes the phase jump: the phase is integrated
    with the current rate. ``start()`` fades the pattern in over ``ramp_cycles``
    cycles; ``stop()`` fades it out and the clock then reports ``running == False``.
    """

    def __init__(self, params: GaitParams):
        self.params = params
        self.phi = 0.0            # right-leg phase, [0, 1)
        self.cycle = 0            # completed right-leg cycles since start
        self.envelope = 0.0
        self.target = 0.0
        self._ramp_pos = 0.0      # 0..1 position inside the current ramp
        self.running = False

    def start(self):
        if not self.running:
            self.phi, self.cycle = 0.0, 0
        self.running = True
        self.target = 1.0

    def stop(self):
        self.target = 0.0

    def halt(self):
        """Immediate stop (no fade-out)."""
        self.target = self.envelope = 0.0
        self.running = False

    @property
    def stopping(self) -> bool:
        return self.running and self.target == 0.0

    def step(self, dt: float) -> Tuple[float, float, float, float]:
        """Advance by ``dt`` seconds. Returns (phi, phi_rate, envelope, envelope_rate)."""
        if not self.running:
            return self.phi, 0.0, 0.0, 0.0
        rate = 1.0 / max(self.params.cycle_period, 1e-3)
        ramp_time = max(self.params.ramp_cycles, 1e-3) * self.params.cycle_period
        d = dt / ramp_time
        if self.target > self._ramp_pos:
            self._ramp_pos = min(self.target, self._ramp_pos + d)
        elif self.target < self._ramp_pos:
            self._ramp_pos = max(self.target, self._ramp_pos - d)
        new_env = smoothstep(self._ramp_pos)
        env_rate = (new_env - self.envelope) / dt if dt > 0 else 0.0
        self.envelope = new_env
        self.phi += rate * dt
        if self.phi >= 1.0:
            self.phi -= 1.0
            self.cycle += 1
        if self.target == 0.0 and self._ramp_pos <= 0.0:
            self.running = False
            self.envelope = 0.0
        return self.phi, rate, self.envelope, env_rate

    def preview(self, horizon: float, dt: float):
        """Yield (t, phi, phi_rate, envelope, envelope_rate) for future samples
        without changing the clock state."""
        saved = (self.phi, self.cycle, self.envelope, self.target, self._ramp_pos, self.running)
        t = 0.0
        try:
            out = [(0.0, self.phi, 1.0 / self.params.cycle_period if self.running else 0.0,
                    self.envelope, 0.0)]
            while t < horizon - 1e-9:
                phi, rate, env, env_rate = self.step(dt)
                t += dt
                out.append((t, phi, rate, env, env_rate))
            return out
        finally:
            (self.phi, self.cycle, self.envelope, self.target,
             self._ramp_pos, self.running) = saved


def joint_targets(pattern: GaitPattern, params: GaitParams, phi: float, envelope: float,
                  phi_rate: float = 0.0, envelope_rate: float = 0.0):
    """URDF joint position/velocity targets (rad, rad/s) keyed by joint name."""
    pos, vel = anatomical_targets(pattern, params, phi, envelope, phi_rate, envelope_rate)
    return (anatomical_to_joint(pos, params.joint_sign),
            anatomical_to_joint(vel, params.joint_sign))


__all__ = ['GaitParams', 'GaitPattern', 'GaitClock', 'make_pattern', 'joint_targets',
           'anatomical_targets', 'anatomical_to_joint', 'joint_to_anatomical',
           'NORMATIVE_KEYPOINTS_DEG', 'DEFAULT_JOINT_SIGN', 'JOINTS']
