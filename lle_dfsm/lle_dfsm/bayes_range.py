"""Offline Bayesian selection of gain and boundary-layer ranges (paper Algorithm 1).

A Gaussian process (Matern 5/2, fixed length scale 0.25 on the [0, 1]^2 rescaled grid,
normalized scores, 1e-8 regularization) models the score g = RMSE / E0. Points whose
L = mu - 2 sigma <= 1 < U = mu + 2 sigma are ambiguous and sampled first (most ambiguous
first). After half the budget, or once no ambiguous point remains, the untested nodes of the
largest provisional rectangle are confirmed from its centre outwards. The result is the
largest axis-aligned rectangle whose enclosed grid nodes all passed in a measured trial.

The search is backend-agnostic: use `run(evaluate)` with a function (k, phi) -> score, or the
ask/tell interface to drive several searches in one Gazebo trial.
"""
import numpy as np


def largest_rectangle(mask, gains, layers):
    """(left, right, bottom, top) indices of the largest-area rectangle of True nodes with
    positive area, first maximum in scan order, or None."""
    mask = np.asarray(mask, bool).reshape(len(gains), len(layers))
    best, best_area = None, 0.0
    for left in range(len(gains) - 1):
        columns = mask[left].copy()
        for right in range(left + 1, len(gains)):
            columns &= mask[right]
            edges = np.flatnonzero(np.diff(np.r_[False, columns, False]))
            for bottom, stop in edges.reshape(-1, 2):
                top = stop - 1
                area = (gains[right] - gains[left]) * (layers[top] - layers[bottom])
                if area > best_area:
                    best_area, best = area, (left, right, bottom, top)
    return best


class GaussianProcess:
    """Noise-free GP regression with a fixed Matern 5/2 kernel (as scikit-learn with
    optimizer=None, normalize_y=True, alpha=1e-8)."""

    def __init__(self, length_scale=0.25, alpha=1e-8):
        self.ls, self.alpha = length_scale, alpha

    def kernel(self, a, b):
        d = np.sqrt(np.maximum(((a[:, None, :] - b[None, :, :]) ** 2).sum(-1), 0.0)) / self.ls
        s = np.sqrt(5.0) * d
        return (1.0 + s + s * s / 3.0) * np.exp(-s)

    def fit(self, x, y):
        self.x = np.asarray(x, float)
        y = np.asarray(y, float)
        self.mean = y.mean()
        self.std = y.std() or 1.0
        k = self.kernel(self.x, self.x) + self.alpha * np.eye(len(self.x))
        self.chol = np.linalg.cholesky(k)
        self.weights = np.linalg.solve(self.chol.T, np.linalg.solve(self.chol, (y - self.mean) / self.std))
        return self

    def predict(self, x):
        ks = self.kernel(np.asarray(x, float), self.x)
        mu = ks @ self.weights
        v = np.linalg.solve(self.chol, ks.T)
        var = np.clip(1.0 - (v * v).sum(0), 0.0, None)
        return mu * self.std + self.mean, np.sqrt(var) * self.std


class BayesianRangeSearch:
    """Algorithm 1 for one joint. Grid order is gain-major, thickness-minor."""

    def __init__(self, gains, layers, budget=200, beta=2.0, length_scale=0.25, score_cap=None):
        """score_cap: if set, scores above it are fitted as score_cap. Pass/fail decisions use
        the measured scores, so the cap only stops a few divergent trials (scores of 100 or more
        in Gazebo when a low gain cannot hold the leg against gravity) from inflating the GP
        scale. None (default) is the paper's algorithm."""
        self.gains = np.asarray(gains, float)
        self.layers = np.asarray(layers, float)
        for axis in (self.gains, self.layers):
            if axis.ndim != 1 or axis.size < 2 or np.any(axis <= 0) or np.any(np.diff(axis) <= 0):
                raise ValueError('grids must be positive and strictly increasing')
        if budget < 5:
            raise ValueError('budget must allow the four corners and the centre')
        self.shape = (len(self.gains), len(self.layers))
        self.grid = np.array([(k, p) for k in self.gains for p in self.layers])
        self.xy = (self.grid - self.grid.min(0)) / np.ptp(self.grid, axis=0)
        self.scores = np.full(len(self.grid), np.nan)
        self.budget, self.beta = budget, beta
        if score_cap is not None and score_cap <= 1.0:
            raise ValueError('score_cap must be above the pass threshold 1')
        self.score_cap = score_cap
        self.gp = GaussianProcess(length_scale)
        n1 = self.shape[1]
        self._initial = [0, n1 - 1, len(self.grid) - n1, len(self.grid) - 1,
                         (self.shape[0] // 2) * n1 + n1 // 2]
        self.order = []
        self.pending = None
        self.stopping_reason = None

    # ---- ask / tell -----------------------------------------------------------------
    def ask(self):
        """Next (index, gain, layer) to evaluate, or None when the search has finished."""
        if self.pending is not None:
            return self.pending
        index = self._next()
        if index is None:
            return None
        self.pending = (index, float(self.grid[index, 0]), float(self.grid[index, 1]))
        return self.pending

    def tell(self, score):
        if self.pending is None:
            raise RuntimeError('tell() without ask()')
        if not np.isfinite(score) or score < 0:
            score = np.inf   # a failed or unstable trial never passes
        index = self.pending[0]
        self.scores[index] = score
        self.order.append(index)
        self.pending = None

    def _next(self):
        seen = ~np.isnan(self.scores)
        for index in self._initial:
            if not seen[index]:
                return index
        if len(self.order) >= self.budget:
            self.stopping_reason = 'budget reached'
            return None
        if seen.all():
            self.stopping_reason = 'grid exhausted'
            return None
        y = self.scores[seen]
        finite = np.isfinite(y)
        # A failed trial (non-finite score) is fitted at a large finite score.
        fill = max(10.0, 2 * np.max(y[finite])) if finite.any() else 10.0
        y = np.where(finite, y, fill)
        if self.score_cap is not None:
            y = np.minimum(y, self.score_cap)
        mu, sd = self.gp.fit(self.xy[seen], y).predict(self.xy)
        lower, upper = mu - self.beta * sd, mu + self.beta * sd
        candidates = (~seen) & (lower <= 1) & (upper > 1)
        possible = np.where(seen, self.scores <= 1, upper <= 1)
        rect = largest_rectangle(possible, self.gains, self.layers)
        if candidates.any() and (len(self.order) < self.budget // 2 or rect is None):
            ambiguity = np.minimum(1 - lower, upper - 1)
            return int(np.argmax(np.where(candidates, ambiguity, -np.inf)))
        if rect is None:
            self.stopping_reason = 'no remaining candidate rectangle'
            return None
        left, right, bottom, top = rect
        inside = np.zeros(self.shape, bool)
        inside[left:right + 1, bottom:top + 1] = True
        unchecked = inside.ravel() & ~seen
        if not unchecked.any():
            self.stopping_reason = 'candidate rectangle confirmed'
            return None
        n1 = self.shape[1]
        centre = 0.5 * (self.xy[left * n1 + bottom] + self.xy[right * n1 + top])
        distance = ((self.xy - centre) ** 2).sum(1)
        return int(np.argmin(np.where(unchecked, distance, np.inf)))

    # ---- results ----------------------------------------------------------------------
    @property
    def done(self):
        return self.pending is None and self.stopping_reason is not None

    def ranges(self):
        """(k_min, k_max, phi_min, phi_max) of the verified rectangle, or None."""
        rect = largest_rectangle(self.scores <= 1, self.gains, self.layers)
        if rect is None:
            return None
        left, right, bottom, top = rect
        return (float(self.gains[left]), float(self.gains[right]),
                float(self.layers[bottom]), float(self.layers[top]))

    def best(self):
        i = int(np.nanargmin(self.scores))
        return float(self.grid[i, 0]), float(self.grid[i, 1]), float(self.scores[i])

    def trials(self):
        return [dict(order=n + 1, gain=float(self.grid[i, 0]), layer=float(self.grid[i, 1]),
                     score=float(self.scores[i])) for n, i in enumerate(self.order)]

    def run(self, evaluate, callback=None):
        """evaluate(gain, layer) -> score; returns ranges()."""
        while True:
            nxt = self.ask()
            if nxt is None:
                break
            _, k, phi = nxt
            score = float(evaluate(k, phi))
            self.tell(score)
            if callback:
                callback(len(self.order), k, phi, score)
        return self.ranges()


def exhaustive(evaluate, gains, layers):
    """Score every grid node (the paper's verification), returns (scores, ranges)."""
    gains, layers = np.asarray(gains, float), np.asarray(layers, float)
    scores = np.array([evaluate(k, p) for k in gains for p in layers])
    rect = largest_rectangle(scores <= 1, gains, layers)
    if rect is None:
        return scores, None
    left, right, bottom, top = rect
    return scores, (gains[left], gains[right], layers[bottom], layers[top])
