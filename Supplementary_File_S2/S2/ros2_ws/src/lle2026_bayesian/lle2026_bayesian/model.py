"""DFSM paper benchmark. Internally, angles are in degrees and time in seconds.

The simulator closes the feedback loop on each third-order joint model. It
returns simulated voltage and motion, with no hardware interface. The right
joints reproduce the paper. Synthetic left references are offset by half a
cycle to animate a four-joint example.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from .tuning import DT, GAINS, LAYERS, PARAMETERS, SAMPLES, reference, transition


NAMES = ('j_hip_r', 'j_knee_r', 'j_hip_l', 'j_knee_l')
COLUMNS = ('q_deg', 'ref_deg', 'u_V', 'k_V', 'phi_deg_s2')
MODES = ('fixed', 'gain', 'layer', 'dual')

# Rows: scaled signal, columns: scaled derivative. Consequents VL to VH = 0 to 4.
GAIN = ((4, 4, 3, 2, 1), (4, 3, 2, 1, 2), (3, 2, 0, 2, 3),
        (2, 1, 2, 3, 4), (1, 2, 3, 4, 4))
LAYER = ((0, 0, 0, 1, 1), (1, 1, 1, 2, 2), (2, 3, 4, 3, 2),
         (2, 2, 1, 1, 1), (1, 1, 0, 0, 0))
Y = np.linspace(0., 1., 101)
TRIANGLES = np.maximum(0., 1. - np.abs(4. * Y - np.arange(5)[:, None]))
WEIGHTS = np.ones_like(Y)
WEIGHTS[[0, -1]] = 0.5
WY = WEIGHTS * Y


def _limits(name, row):
    if not isinstance(row, (tuple, list)) or len(row) != 4 or not all(
            isinstance(x, (int, float, np.integer, np.floating))
            and not isinstance(x, bool) and math.isfinite(x) for x in row):
        raise ValueError(f'{name} needs four finite numeric range endpoints')
    a, b, c, d = row
    if not (a < b and c < d and a in GAINS and b in GAINS and c in LAYERS and d in LAYERS):
        raise ValueError(f'{name} range must have positive area on the training grid')
    return tuple(float(x) for x in row)


def read_ranges(filename=None):
    """Read either the included search ranges or a JSON log produced by the tuner."""
    if not filename:
        # Prefer a local source checkout when invoked directly without a ROS overlay.
        filename = Path(__file__).resolve().parents[1] / 'config' / 'ranges.json'
        if not filename.is_file():
            from ament_index_python.packages import get_package_share_directory
            base = Path(get_package_share_directory('lle2026_bayesian'))
            filename = base / 'config' / 'ranges.json'
    raw = json.loads(Path(filename).read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError('Expected a JSON object with hip and knee ranges')
    return {name: _limits(name, raw.get(name)) for name in ('hip', 'knee')}


def active(x):
    """Return the two adjacent labels and their clipped triangular grades."""
    u = max(0., min(4., 2. * x + 2.))
    i = min(int(u), 3)
    return ((i, 1. - (u-i)), (i+1, u-i))


def centroid(x, derivative, rules):
    """Mamdani min/max inference followed by 101-point trapezoidal integration."""
    heights = [0.] * 5
    columns = active(derivative)
    for i, a in active(x):
        for j, b in columns:
            index = rules[i][j]
            heights[index] = max(heights[index], min(a, b))
    aggregate = np.maximum.reduce(np.minimum(TRIANGLES, np.asarray(heights)[:, None]))
    return float(aggregate @ WY) / float(aggregate @ WEIGHTS)


class Joint:
    """One 20 s WBDS01 trial at 1 ms. Seed 0 removes measurement noise."""

    def __init__(self, name, limits, seed=7, phase=0., mode='dual'):
        if mode not in MODES:
            raise ValueError('mode must be dual, fixed, gain or layer')
        if name not in PARAMETERS:
            raise ValueError('name must be hip or knee')
        if not math.isfinite(phase):
            raise ValueError('phase in cycles must be finite')
        if not isinstance(seed, (int, np.integer)) or isinstance(seed, bool) or seed < 0:
            raise ValueError('seed must be a nonnegative integer')
        self.mode = mode
        self.limits = _limits(name, limits)
        model, _, coeff = PARAMETERS[name]
        b, a3, a2, a1, a0 = model
        self.beta = b / a3
        self.alpha = a0/a3, a1/a3, a2/a3
        self.transition = transition(model)
        time = DT * np.arange(SAMPLES)
        r = reference(coeff, phase)
        self.x = r[0, :3].tolist()
        noise = np.zeros((SAMPLES, 3))
        if seed:
            noise = np.random.default_rng(seed).normal(size=noise.shape) * [.02, .5, 10.]
        pulses = .8 * ((time >= 4) & (time < 7))
        pulses += .3 * np.sin(12 * np.pi * time) * ((time >= 10) & (time < 15))
        self.samples = np.column_stack((r, noise, pulses)).tolist()
        self.n = self.clipped = 0
        self.sse = self.tv = 0.
        self.sf = self.ef = self.previous = None

    def step(self):
        """Return one pre-update sample in COLUMNS order, then advance the model."""
        if self.n >= SAMPLES:
            raise StopIteration('End of simulation')
        q, v, a = self.x
        r, dr, ddr, jerk, nq, nv, na, pulse = self.samples[self.n]
        qm, vm, am = q+nq, v+nv, a+na
        e, de, dde = r-qm, dr-vm, ddr-am
        surface = dde + 50*de + 625*e
        if self.n == 0:
            self.sf, self.ef = surface, e
        ds, df = 50*(surface-self.sf), 50*(e-self.ef)
        self.sf += DT*ds
        self.ef += DT*df
        k0, k1, p0, p1 = self.limits

        # Hold each unscheduled parameter at its training-selected fixed setting.
        k, phi = 8., 200.
        if self.mode in ('dual', 'gain'):
            k = k0 + (k1-k0) * centroid(.0512*surface, .0000256*ds, GAIN)
        if self.mode in ('dual', 'layer'):
            phi = p0 + (p1-p0) * centroid(50*e, .05*df, LAYER)
        a0, a1, a2 = self.alpha
        nominal = jerk + a2*am + a1*vm + a0*qm + 50*dde + 625*de
        u = nominal/self.beta + k*max(-1., min(1., surface/phi))
        applied = max(-12., min(12., u))

        # Apply the external load after voltage clipping. It uses true velocity.
        resistance = .015 * math.copysign(max(abs(v)-15., 0.), v)
        drive = applied + pulse - resistance
        self.x = [m*q + n*v + l*a + b*drive for m, n, l, b in self.transition]
        if not all(math.isfinite(z) for z in (*self.x, k, phi, u)):
            raise ArithmeticError('Non-finite state or controller output')
        self.sse += (r-q)**2
        if self.n:
            self.tv += abs(applied-self.previous)
        self.previous = applied
        self.clipped += int(abs(applied) >= 12.)
        self.n += 1
        return (q, r, applied, k, phi)

    def metrics(self):
        if not self.n:
            raise ValueError('No samples')
        return dict(samples=self.n, rmse_deg=math.sqrt(self.sse/self.n),
                    tv_V_s=self.tv/(self.n*DT), clipped_samples=self.clipped)


def simulate(ranges, mode='dual', seed=7):
    """Return [20000, 4, 5] samples ordered by NAMES and COLUMNS.

    The left reference leads by half a cycle. Each independent joint uses the
    same evaluation seed and load schedule. The left profiles are illustrative.
    """
    out = np.empty((SAMPLES, len(NAMES), len(COLUMNS)), dtype=np.float64)
    for index, joint_name in enumerate(NAMES):
        name = joint_name.split('_')[1]
        phase = .5 if joint_name.endswith('_l') else 0.
        joint = Joint(name, ranges[name], seed=seed, phase=phase, mode=mode)
        for n in range(SAMPLES):
            out[n, index, :] = joint.step()
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description='Reproduce WBDS01 metrics from the simulation.')
    parser.add_argument('--ranges', help='JSON produced by the offline Bayesian search')
    parser.add_argument('--seed', type=int, default=7, help='default 7, 0 disables sensor noise')
    parser.add_argument('--mode', choices=MODES, default='dual')
    args = parser.parse_args(argv)
    limits = read_ranges(args.ranges)
    result = {}
    for joint in ('hip', 'knee'):
        trial = Joint(joint, limits[joint], seed=args.seed, mode=args.mode)
        for _ in range(SAMPLES):
            trial.step()
        result[joint] = trial.metrics()
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
