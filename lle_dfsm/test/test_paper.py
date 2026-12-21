"""ROS-independent checks of the Python port against the paper (Supplementary File S1).

paper_bo_log.json holds the evaluation order, scores and ranges of the original sequential
search (smc_bo_refined_200.json of S1).
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lle_dfsm import params as P  # noqa: E402
from lle_dfsm.bayes_range import BayesianRangeSearch, GaussianProcess, largest_rectangle  # noqa: E402
from lle_dfsm.fuzzy import DualScheduler, infer  # noqa: E402
from lle_dfsm.reference import fourier  # noqa: E402
from lle_dfsm.simulation import JointTrial  # noqa: E402
from lle_dfsm.urdf_model import drive_model  # noqa: E402

LOG = json.loads((Path(__file__).parent / 'data' / 'paper_bo_log.json').read_text())


@pytest.mark.parametrize('joint,trials', [('hip', 160), ('knee', 126)])
def test_search_reproduces_paper(joint, trials):
    trial = JointTrial(joint, load='training', seed=1)
    search = BayesianRangeSearch(P.GAINS, P.LAYERS, budget=200)
    ranges = search.run(lambda k, phi: trial.run(k, phi)['rmse_deg'] / P.E0[joint])
    assert ranges == P.PAPER_RANGES[joint]
    assert len(search.order) == trials
    assert [[t['gain'], t['layer']] for t in search.trials()] == LOG[joint]['order']
    assert np.allclose([t['score'] for t in search.trials()], LOG[joint]['scores'], atol=1e-9)


def test_minimum_error_pair():
    # Paper: lowest training RMSE at 8 V and 200 deg/s^2, 0.01326 (hip) and 0.02951 deg (knee).
    assert JointTrial('hip').run(8.0, 200.0)['rmse_deg'] == pytest.approx(0.01326, abs=5e-6)
    assert JointTrial('knee').run(8.0, 200.0)['rmse_deg'] == pytest.approx(0.02951, abs=5e-6)


def test_fuzzy_worked_example():
    # Figures 2 and 3: hip kappa 0.4872, knee kappa 0.3591, rho 0.0842 (rounded inputs).
    assert infer(0.456, 0.024, P.RULE_GAIN) == pytest.approx(0.4872, abs=5e-4)
    assert infer(-0.238, 0.027, P.RULE_GAIN) == pytest.approx(0.3591, abs=5e-4)
    assert infer(-1.0, -0.058, P.RULE_LAYER) == pytest.approx(0.0842, abs=5e-4)


def test_dual_controller_stays_in_ranges():
    trace = JointTrial('hip', load='evaluation', seed=7, duration=3.0).run(
        ranges=P.PAPER_RANGES['hip'], trace=True)['trace']
    k, phi = trace[:, 4], trace[:, 5]
    assert k.min() >= 4.625 and k.max() <= 8.0
    assert phi.min() >= 200.0 and phi.max() <= 425.0


def test_gp_matches_sklearn_if_available():
    sk = pytest.importorskip('sklearn.gaussian_process')
    from sklearn.gaussian_process.kernels import Matern
    rng = np.random.default_rng(0)
    x, y, xs = rng.random((12, 2)), rng.random(12) * 3, rng.random((40, 2))
    ref = sk.GaussianProcessRegressor(kernel=Matern(0.25, nu=2.5), alpha=1e-8, optimizer=None,
                                      normalize_y=True).fit(x, y)
    mu_ref, sd_ref = ref.predict(xs, return_std=True)
    mu, sd = GaussianProcess(0.25).fit(x, y).predict(xs)
    assert np.allclose(mu, mu_ref, atol=1e-8) and np.allclose(sd, sd_ref, atol=1e-6)


def test_largest_rectangle():
    gains, layers = np.arange(4.0) + 1, np.arange(3.0) + 1
    mask = np.ones((4, 3), bool)
    mask[0, 0] = False
    assert largest_rectangle(mask, gains, layers) == (1, 3, 0, 2)
    assert largest_rectangle(np.zeros((4, 3), bool), gains, layers) is None


def test_fourier_derivatives():
    t = np.array([0.3, 1.1])
    h = 1e-5
    r, rp, rm = (fourier(P.GAIT_WBDS01['knee'], 2.5, t + d) for d in (0, h, -h))
    assert np.allclose((rp[:, :3] - rm[:, :3]) / (2 * h), r[:, 1:], rtol=1e-5, atol=1e-4)


def test_drive_model():
    b, a3, a2, a1, a0 = drive_model(0.5, 100.0, 0.1171, 0.05, 1.7861)
    assert b == pytest.approx(0.5 * 180 / math.pi)
    assert (a3, a2, a1, a0) == pytest.approx((0.001171, 0.1176, 0.067861, 1.7861))
