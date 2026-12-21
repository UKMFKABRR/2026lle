"""Type-1 Mamdani systems of the DFSM controller (paper Tables 3 and 4, Equations 8-12)."""
import numpy as np

from . import params as P

_Y = np.linspace(0.0, 1.0, 101)
_OUT_MF = np.clip(1.0 - np.abs(np.arange(5)[:, None] - 4.0 * _Y), 0.0, None)
_W = np.ones(101)
_W[[0, -1]] = 0.5   # trapezoidal rule weights
_CENTRES2 = np.arange(-2, 3)


def input_grades(x):
    """Grades of NL, NM, ZE, PM, PL for a normalized input, max(0, 1 - 2|x - c|)."""
    x = min(1.0, max(-1.0, float(x)))
    return np.maximum(0.0, 1.0 - np.abs(2.0 * x - _CENTRES2))


def infer(u, v, rules):
    """Centroid in [0, 1] for normalized inputs u (rows) and v (columns)."""
    fire = np.minimum.outer(input_grades(u), input_grades(v))
    heights = np.zeros(5)
    np.maximum.at(heights, rules.ravel(), fire.ravel())
    agg = np.max(np.minimum(heights[:, None], _OUT_MF), axis=0)
    return float(agg @ (_W * _Y)) / float(agg @ _W)


class DualScheduler:
    """Online gain and layer-thickness scheduling within ranges from the Bayesian search.

    ranges = (k_min, k_max, phi_min, phi_max). fixed_gain / fixed_layer bypass one system,
    which gives the paper's gain-only and thickness-only controllers.
    """

    def __init__(self, ranges, fixed_gain=None, fixed_layer=None, dt=P.DT, bandwidth=P.FILTER_BW):
        self.k_min, self.k_max, self.phi_min, self.phi_max = map(float, ranges)
        self.fixed_gain, self.fixed_layer = fixed_gain, fixed_layer
        self.dt, self.bw = dt, bandwidth
        self.s_hat = self.e_hat = None

    def reset(self):
        self.s_hat = self.e_hat = None

    def __call__(self, s, e):
        if self.s_hat is None:
            self.s_hat, self.e_hat = s, e
        ds = self.bw * (s - self.s_hat)
        de = self.bw * (e - self.e_hat)
        self.s_hat += self.dt * ds
        self.e_hat += self.dt * de
        if self.fixed_gain is None:
            kappa = infer(P.SCALE_S * s, P.SCALE_DS * ds, P.RULE_GAIN)
            k = self.k_min + (self.k_max - self.k_min) * kappa
        else:
            k = self.fixed_gain
        if self.fixed_layer is None:
            rho = infer(P.SCALE_E * e, P.SCALE_DE * de, P.RULE_LAYER)
            phi = self.phi_min + (self.phi_max - self.phi_min) * rho
        else:
            phi = self.fixed_layer
        return k, phi
