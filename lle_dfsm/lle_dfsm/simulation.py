"""Offline joint simulation of the paper (Algorithm 2): sampled DFSM / fixed SMC on the
identified third-order model with measurement noise, voltage clipping and load (Eq. 17).

This is the "model" backend of the Bayesian range search. The Gazebo backend runs the same
control law inside the ros2_control controller lle_dfsm_controller/DfsmController.
"""
import math

import numpy as np

from . import params as P
from .fuzzy import DualScheduler
from .plant import ThirdOrderModel
from .reference import fourier, rectified


def load_profile(kind, time):
    """Velocity-independent part of Equation (17) and the resistance parameters."""
    cfg = P.LOADS[kind]
    t = np.asarray(time)
    pulse = 0.8 * ((t >= cfg['step'][0]) & (t < cfg['step'][1]))
    pulse = pulse + 0.3 * np.sin(2 * np.pi * cfg['f'] * t) * ((t >= cfg['osc'][0]) & (t < cfg['osc'][1]))
    return pulse, cfg['c'], cfg['v0']


class JointTrial:
    """One joint, one reference, one load schedule and one noise seed (seed 0 = no noise).

    model: (b, a3, a2, a1, a0) used by the controller; plant_multiplier scales the true input
    matrix as in the paper's stress test.
    """

    def __init__(self, joint, reference='gait', load='training', seed=None, model=None,
                 period=P.GAIT_PERIOD, coefficients=None, duration=P.DURATION, dt=P.DT,
                 voltage_limit=P.VOLTAGE_LIMIT, plant_multiplier=1.0, resistance=None):
        self.joint, self.dt = joint, dt
        self.model = ThirdOrderModel(*(model or P.PLANTS[joint]))
        self.ad, self.bd = self.model.discrete(dt)
        self.time = np.arange(int(round(duration / dt))) * dt
        if reference == 'gait':
            self.ref = fourier(coefficients or P.GAIT_WBDS01[joint], period, self.time)
        elif reference == 'rectified':
            self.ref = rectified(joint, self.time, dt)
        else:
            self.ref = np.asarray(reference, dtype=float)
        if seed is None:
            seed = 1 if load == 'training' else 7
        if seed:
            self.noise = np.random.default_rng(seed).normal(size=(len(self.time), 3)) * P.NOISE_STD
        else:
            self.noise = np.zeros((len(self.time), 3))
        self.pulse, self.c, self.v0 = load_profile(load, self.time)
        if resistance is not None:
            self.c = resistance
        self.vlim = voltage_limit
        self.multiplier = plant_multiplier

    def run(self, gain=None, layer=None, ranges=None, trace=False):
        """Fixed (gain, layer) or scheduled (ranges and None for the scheduled parameter)."""
        scheduler = None
        if gain is None or layer is None:
            if ranges is None:
                raise ValueError('scheduled parameters need ranges')
            scheduler = DualScheduler(ranges, fixed_gain=gain, fixed_layer=layer, dt=self.dt)
        k, phi = gain, layer
        beta = self.model.beta
        x = self.ref[0, :3].copy()
        ad, bd = self.ad, self.bd * self.multiplier
        sse = tv = 0.0
        clip = outer = 0
        peak = 0.0
        prev = None
        rows = []
        for n in range(len(self.time)):
            r, dr, ddr, jerk = self.ref[n]
            q, dq, ddq = x + self.noise[n]
            e, de, dde = r - q, dr - dq, ddr - ddq
            s = dde + P.LAMBDA2 * de + P.LAMBDA1 * e
            if scheduler is not None:
                k, phi = scheduler(s, e)
            h = self.model.nominal(jerk, q, dq, ddq, de, dde, P.LAMBDA1, P.LAMBDA2)
            ratio = s / phi
            u = h / beta + k * max(-1.0, min(1.0, ratio))
            ua = max(-self.vlim, min(self.vlim, u))
            w = self.pulse[n] - self.c * math.copysign(1.0, x[1]) * max(0.0, abs(x[1]) - self.v0) \
                if x[1] != 0 else self.pulse[n]
            err = r - x[0]
            sse += err * err
            peak = max(peak, abs(err))
            if prev is not None:
                tv += abs(ua - prev)
            prev = ua
            clip += abs(u) >= self.vlim
            outer += abs(ratio) >= 1.0
            if trace:
                rows.append((self.time[n], r, x[0], ua, k, phi, w))
            x = ad @ x + bd * (ua + w)
        n = len(self.time)
        duration = n * self.dt
        result = dict(rmse_deg=math.sqrt(sse / n), tv_V_s=tv / duration, peak_error_deg=peak,
                      sat_pct=100.0 * clip / n, outer_samples=outer)
        if trace:
            result['trace'] = np.array(rows)
        return result
