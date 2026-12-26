"""Offline Bayesian tuning for the two independent simulated exoskeleton joints.

The scalar trial runs a 20 s fixed-controller simulation for each selected
point. The GP never sees untested scores. Full-grid mode batches the 551
independent simulations across each time step. All angles use degrees, time
uses seconds and k_u is an input-side voltage. These ranges describe the
manuscript's simulated plant and loads, with no hardware calibration.
"""

import argparse
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
from scipy.linalg import expm


DT = 0.001
SAMPLES = 20_000
SEED = 1
GAINS = 1.25 + 0.375 * np.arange(19)
LAYERS = 200.0 + 25.0 * np.arange(29)
GRID = np.array([(k, phi) for k in GAINS for phi in LAYERS])
XY = (GRID - GRID.min(axis=0)) / np.ptp(GRID, axis=0)

# Derived gait data: Fukuchi, Fukuchi & Duarte, WBDS v6, CC BY 4.0.
# https://doi.org/10.6084/m9.figshare.5722711.v6, WBDS01 comfortable gait,
# right joint angles fitted with four Fourier harmonics, knee sign reversed.
# (b, a3, a2, a1, a0), training RMSE limit (deg), WBDS01 Fourier coefficients.
PARAMETERS = {
    "hip": (
        (26.459, 0.002, 0.237, 1.607, 4.661), 0.0467794,
        (21.512, 19.001, -3.136, -2.851, -1.094, -0.608, 1.993, -0.468, -0.123),
    ),
    "knee": (
        (25.991, 0.002, 0.065, 0.566, 1.733), 0.0724734,
        (-23.336, 1.033, 24.393, 17.376, -5.320, 2.236, -5.523, 2.016, -0.929),
    ),
}


def reference(coefficients, phase=0.0):
    """Return angle (degree) and its first three derivatives, phase in cycles."""
    t = DT * np.arange(SAMPLES)
    r = np.zeros((SAMPLES, 4))
    r[:, 0] = coefficients[0]
    for h in range(1, 5):
        jw = 2j * np.pi * h / 2.5
        term = (coefficients[2*h-1] - 1j * coefficients[2*h]) * np.exp(jw * (t + phase * 2.5))
        for order in range(4):
            r[:, order] += (jw**order * term).real
    return r


def transition(model):
    """Exact zero-order hold for angle, velocity, acceleration and applied voltage."""
    b, a3, a2, a1, a0 = model
    augmented = np.array([
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [-a0/a3, -a1/a3, -a2/a3, b/a3],
        [0, 0, 0, 0],
    ])
    return expm(DT * augmented)[:3].tolist()


def _training_data(coefficients):
    t = DT * np.arange(SAMPLES)
    r = reference(coefficients)
    noise = np.random.default_rng(SEED).normal(size=(SAMPLES, 3)) * [0.02, 0.5, 10]
    pulse = 0.8 * ((t >= 6) & (t < 8))
    pulse += 0.3 * np.sin(2 * np.pi * 5 * t) * ((t >= 12) & (t < 16))
    return r, noise, pulse


def _clip_scalar(x, bound):
    return -bound if x < -bound else bound if x > bound else x


def _clip_batch(x, bound):
    return np.clip(x, -bound, bound)


class _TrainingTrial:
    """Precompute the common signals, leaving all feedback inside each simulation."""

    def __init__(self, joint):
        model, self.limit, coefficients = PARAMETERS[joint]
        b, a3, a2, a1, a0 = model
        self.transition = transition(model)
        r, noise, pulse = _training_data(coefficients)
        self.initial = r[0, :3].tolist()
        # S = S0 - [625, 50, 1] x, H/beta = U0 + feedback @ x.
        # Noise enters measured feedback only. The load uses true velocity.
        feedback = np.array([a0, a1 - 625*a3, a2 - 50*a3]) / b
        self.feedback = feedback.tolist()
        s0 = (r[:, :3] - noise) @ [625, 50, 1]
        u0 = a3/b * (r[:, 3] + 50*r[:, 2] + 625*r[:, 1]) + noise @ feedback
        self.samples = np.column_stack((r[:, 0], s0, u0, pulse)).tolist()

    def rmse(self, gain, phi):
        """Return tracking RMSE for a fixed pair or parallel arrays of pairs."""
        clip = _clip_scalar if np.isscalar(gain) else _clip_batch
        q, v, a = self.initial
        h0, h1, h2 = self.feedback
        (m00, m01, m02, b0), (m10, m11, m12, b1), (m20, m21, m22, b2) = self.transition
        sse = 0.0
        for ref, s0, u0, pulse in self.samples:
            s = s0 - 625*q - 50*v - a
            command = u0 + h0*q + h1*v + h2*a + gain * clip(s/phi, 1.0)
            load = pulse - 0.01 * (v - clip(v, 20.0))
            drive = clip(command, 12.0) + load
            sse += (ref - q)**2
            q, v, a = (
                m00*q + m01*v + m02*a + b0*drive,
                m10*q + m11*v + m12*a + b1*drive,
                m20*q + m21*v + m22*a + b2*drive,
            )
        return np.sqrt(sse / SAMPLES)


def _largest_rectangle(mask):
    """Find the first maximum-area positive rectangle of passing grid nodes."""
    rows = mask.reshape(len(GAINS), len(LAYERS))
    best, best_area = None, 0
    for left in range(len(GAINS) - 1):
        cols = rows[left].copy()
        for right in range(left + 1, len(GAINS)):
            cols &= rows[right]
            if not cols.any():
                break
            edges = np.flatnonzero(np.diff(np.concatenate(([False], cols, [False]))))
            for start, stop in edges.reshape(-1, 2):
                # The uniform spacings scale every area by the same factor.
                area = (right - left) * (stop - 1 - start)
                if area > best_area:
                    best_area = area
                    best = [float(GAINS[left]), float(GAINS[right]),
                            float(LAYERS[start]), float(LAYERS[stop-1])]
    return best


def _inside(box):
    lo, hi, thin, thick = box
    k, phi = GRID.T
    return (lo <= k) & (k <= hi) & (thin <= phi) & (phi <= thick)


def _adaptive(trial, budget):
    """Collect actual simulations in selection order, starting at corners and centre."""
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import Matern

    order = []
    errors = np.full(len(GRID), np.nan)

    def evaluate(i):
        value = trial.rmse(*GRID[i].tolist())
        if not np.isfinite(value):
            raise ArithmeticError(f"Nonfinite RMSE at grid point {i}")
        errors[i] = value
        order.append(i)

    for i in (0, len(LAYERS)-1, len(GRID)-len(LAYERS), len(GRID)-1, len(GRID)//2):
        evaluate(i)
    gp = GaussianProcessRegressor(
        kernel=Matern(length_scale=0.25, nu=2.5),
        alpha=1e-8, optimizer=None, normalize_y=True,
    )
    while len(order) < budget:
        seen = np.isfinite(errors)
        scores = errors / trial.limit
        gp.fit(XY[seen], scores[seen])
        mean, std = gp.predict(XY, return_std=True)
        lower, upper = mean - 2*std, mean + 2*std
        box = _largest_rectangle(np.where(seen, scores <= 1, upper <= 1))
        uncertain = ~seen & (lower <= 1) & (upper > 1)
        if uncertain.any() and (len(order) < budget/2 or box is None):
            ambiguity = np.minimum(1 - lower, upper - 1)
            i = np.argmax(np.where(uncertain, ambiguity, -np.inf))
        elif box is not None:
            zone = _inside(box)
            unchecked = zone & ~seen
            if not unchecked.any():
                break
            centre = 0.5 * (XY[zone].min(axis=0) + XY[zone].max(axis=0))
            dist2 = ((XY - centre)**2).sum(axis=1)
            i = np.argmin(np.where(unchecked, dist2, np.inf))
        else:
            break
        evaluate(int(i))
    return errors, order


def _exhaustive(trial):
    errors = trial.rmse(*GRID.T)
    if not np.isfinite(errors).all():
        raise ArithmeticError("Nonfinite RMSE in exhaustive simulation")
    return errors


def tune(joint, *, budget=200, full_grid=False, verify=False):
    """Return ranges, evaluation count and an ordered trial log for one joint.

    The adaptive budget includes five initial trials and all confirmations.
    Full-grid mode independently evaluates every pair. Verification runs that
    same exhaustive check after adaptive selection, outside its budget.
    A missing measured positive-area rectangle gives ranges=None.
    """
    from threadpoolctl import threadpool_limits

    if joint not in PARAMETERS:
        raise ValueError("joint must be 'hip' or 'knee'")
    if not isinstance(budget, int) or not 5 <= budget <= len(GRID):
        raise ValueError(f"budget must be an integer from 5 to {len(GRID)}")
    if full_grid and verify:
        raise ValueError("verification requires adaptive selection")

    with threadpool_limits(limits=1):
        trial = _TrainingTrial(joint)
        if full_grid:
            errors, order = _exhaustive(trial), list(range(len(GRID)))
        else:
            errors, order = _adaptive(trial, budget)
        # Unknown scores remain NaN and can never enter the final rectangle.
        box = _largest_rectangle(errors <= trial.limit)
        result = {
            "ranges": box,
            "evaluations": len(order),
            "rmse_limit_deg": trial.limit,
            "trials": [
                {"gain_v": float(GRID[i, 0]), "phi_deg_s2": float(GRID[i, 1]),
                 "rmse_deg": float(errors[i]), "score": float(errors[i] / trial.limit)}
                for i in order
            ],
        }
        if verify:
            reference = _exhaustive(trial)
            expected = _largest_rectangle(reference <= trial.limit)
            delta = float(np.max(np.abs(reference[order] - errors[order])))
            result["verification"] = {
                "evaluations": len(GRID),
                "ranges": expected,
                "max_rmse_difference_deg": delta,
                "passed": box is not None and box == expected and delta < 1e-10,
            }
    return result


def main(argv=None):
    """Generate a range file for both joints and preserve the selection log."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("ranges.json"))
    parser.add_argument("--budget", type=int, default=200,
                        help="adaptive trials per joint including confirmation (default 200)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--verify", action="store_true",
                      help="compare adaptive results against all 551 simulations per joint")
    mode.add_argument("--full-grid", action="store_true",
                      help="run 551 simulations per joint without adaptive tuning")
    args = parser.parse_args(argv)
    if not 5 <= args.budget <= len(GRID):
        parser.error(f"--budget must be between 5 and {len(GRID)}")
    summaries = {}
    for joint in PARAMETERS:
        result = tune(joint, budget=args.budget, full_grid=args.full_grid, verify=args.verify)
        if result["ranges"] is None:
            parser.error(f"{joint}: no verified rectangle, no file written")
        if args.verify and not result["verification"]["passed"]:
            parser.error(f"{joint}: exhaustive verification failed, no file written")
        summaries[joint] = result
        print(f"{joint}: {result['ranges']} from {result['evaluations']} trials", flush=True)
    payload = {j: r["ranges"] for j, r in summaries.items()}
    payload["metadata"] = {
        "method": "full_grid" if args.full_grid else "bayesian",
        "budget_per_joint": len(GRID) if args.full_grid else args.budget,
        "range_order": ["gain_min_v", "gain_max_v", "phi_min_deg_s2", "phi_max_deg_s2"],
        "reference": "WBDS01 comfortable, 2.5 s per cycle",
        "dt_s": DT, "samples": SAMPLES, "seed": SEED,
        "joints": summaries,
    }
    # A reader sees a complete file even during a later tuning run.
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", dir=args.output.parent, encoding="utf-8",
                            delete=False) as f:
        pending = Path(f.name)
        json.dump(payload, f, indent=2, allow_nan=False)
        f.write("\n")
    pending.replace(args.output)
    if args.verify:
        print("Both searches agree with exhaustive simulation.")
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
