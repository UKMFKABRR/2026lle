"""Prescribed joint trajectories (paper Equation 16 and the filtered rectified sinusoids)."""
import numpy as np

from .plant import ThirdOrderModel


def fourier(coefficients, period, time):
    """Angle and its first three time derivatives, shape (len(time), 4), in degrees."""
    c = coefficients
    time = np.asarray(time, dtype=float)
    r = np.zeros((len(time), 4))
    r[:, 0] = c[0]
    for h in range(1, (len(c) - 1) // 2 + 1):
        w = 2.0 * np.pi * h / period
        z = (c[2 * h - 1] - 1j * c[2 * h]) * np.exp(1j * w * time)
        for order in range(4):
            r[:, order] += ((1j * w) ** order * z).real
    return r


def rectified(joint, time, dt=0.001):
    """Second test reference: max(0, 10 sin t) (hip) or min(0, 20 sin(t + pi)) (knee) through
    12^3/(s + 12)^3, started 31,415 samples early."""
    ad, bd = ThirdOrderModel(1728.0, 1.0, 36.0, 432.0, 1728.0).discrete(dt)
    n_out = len(time)
    r = np.zeros((n_out, 4))
    x = np.zeros(3)
    for n in range(-31415, n_out):
        a = max(0.0, 10 * np.sin(n * dt)) if joint == 'hip' else min(0.0, 20 * np.sin(n * dt + np.pi))
        if n >= 0:
            r[n, :3] = x
            r[n, 3] = 1728 * (a - x[0]) - 432 * x[1] - 36 * x[2]
        x = ad @ x + bd * a
    return r


def fit_fourier(angles, harmonics=4):
    """Least-squares fit of a gait cycle sampled at 0..99 % phase (paper's reference fit)."""
    angles = np.asarray(angles, dtype=float)[:100]
    phase = np.arange(len(angles)) / 100.0
    cols = [np.ones_like(phase)]
    for h in range(1, harmonics + 1):
        cols += [np.cos(2 * np.pi * h * phase), np.sin(2 * np.pi * h * phase)]
    coef, *_ = np.linalg.lstsq(np.column_stack(cols), angles, rcond=None)
    return tuple(float(v) for v in coef)
