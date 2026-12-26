"""Check the unit boundary between the numerical experiment and the ROS rig."""
import csv
import json

import numpy as np
import pytest

from lle2026_bayesian.trajectory import JOINTS, SAMPLES, Track, unpack, write_trial


def example():
    samples = np.zeros((SAMPLES, 4, 5))
    samples[:, :, 0] = np.cos(np.arange(SAMPLES)[:, None]*.005)*[15., -34., -15., 34.]
    samples[:, :, 2] = 12.0
    return samples


def test_spline_and_rest():
    track = Track(example())
    assert len(track.seconds) == 2003
    np.testing.assert_allclose(np.rad2deg(track.desired(0.)[0]), [15,-34,0,-15,34,0])
    np.testing.assert_allclose(track.q[:, [2,5]], 0.)
    for t in [-1., 21.]:
        np.testing.assert_allclose(track.desired(t), 0., atol=1e-12)
    assert np.all(np.diff(track.seconds)>0)


def test_reject_invalid_target():
    for value in [np.nan, np.inf, -180.]:
        data = example()
        data[0, 0, 0] = value
        with pytest.raises(ValueError):
            Track(data)


def test_broadcaster_order_and_partial_states():
    q, effort = unpack(JOINTS[::-1], range(6), range(1, 7))
    assert q == [5,4,3,2,1,0] and effort == [6,5,4,3,2,1]
    assert np.isnan(unpack(JOINTS, range(6), [])[1]).all()
    assert unpack(JOINTS, [1], []) is None
    assert unpack(JOINTS[:5], range(5), []) is None
    assert unpack(JOINTS, [np.nan]*6, []) is None
    assert unpack(JOINTS+(JOINTS[0],), range(7), []) is None


def test_trial_scoring_and_preservation(tmp_path):
    track = Track(example())
    t = np.arange(0, 20., .01)
    records = list(zip(t, track.f(t)+np.deg2rad(1.5), np.zeros((len(t), 6))))
    path, summary = write_trial(tmp_path, track, records, {})
    assert summary['complete']
    np.testing.assert_allclose(list(summary['rmse_deg'].values()), 1.5)
    with (path/'gazebo.csv').open() as stream:
        rows = list(csv.reader(stream))
    assert len(rows)==2001 and len(rows[0])==19
    other, short = write_trial(tmp_path, track, records[:5], {})
    assert other != path and not short['complete']
    assert json.loads((path/'summary.json').read_text())==summary
    with pytest.raises(ValueError):
        write_trial(tmp_path, track, records[::-1], {})
