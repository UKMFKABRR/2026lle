import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from lle2026_bayesian.model import Joint, SAMPLES, read_ranges, simulate

RANGES = {'hip': [4.625, 8., 200., 425.], 'knee': [5.75, 8., 200., 350.]}


class ModelTest(unittest.TestCase):
    def test_reproduces_s1_evaluation(self):
        # WBDS01, 20 s, seed 7. Columns are RMSE, total variation per second, clips.
        expected = {
            'hip': {'fixed': (.01870125201864, 1623.4637861642, 0),
                    'gain': (.02086924961547, 1404.0782112185, 0),
                    'layer': (.02075065385874, 1272.1163804733, 0),
                    'dual': (.02318958255043, 1112.5765103098, 0)},
            'knee': {'fixed': (.04527638775558, 1762.4530168839, 2),
                     'gain': (.04873240484900, 1608.5588230704, 1),
                     'layer': (.04871659920068, 1537.0787718443, 1),
                     'dual': (.05242639662565, 1409.5306434886, 0)}}
        for joint, scenarios in expected.items():
            for mode, (err, variation, clips) in scenarios.items():
                with self.subTest(joint=joint, mode=mode):
                    j = Joint(joint, RANGES[joint], mode=mode)
                    for _ in range(SAMPLES):
                        j.step()
                    metrics = j.metrics()
                    self.assertAlmostEqual(metrics['rmse_deg'], err, places=9)
                    self.assertAlmostEqual(metrics['tv_V_s'], variation, places=6)
                    self.assertEqual(metrics['clipped_samples'], clips)
                    with self.assertRaises(StopIteration):
                        j.step()

    def test_four_joint_output_and_worked_example(self):
        # 10.25 s under the sine load. Expected k_u and phi from S1/worked_sample.csv.
        out = simulate(RANGES)
        self.assertEqual(out.shape, (20_000, 4, 5))
        self.assertTrue(np.isfinite(out).all())
        self.assertTrue((np.abs(out[:, :, 2]) <= 12.).all())
        np.testing.assert_allclose(out[10_250, :2, 3:],
                                   [[6.2693810060, 218.95271423],
                                    [6.5579453883, 212.62216596]], atol=1e-7, rtol=0.)
        # Only the desired angle is shifted. Both legs share the load schedule.
        np.testing.assert_allclose(out[:-1250, 2:, 1], out[1250:, :2, 1],
                                   atol=1e-10, rtol=0.)
        for i, name in enumerate(('hip', 'knee', 'hip', 'knee')):
            low, high, thin, thick = RANGES[name]
            self.assertTrue((out[:, i, 3] >= low).all() and (out[:, i, 3] <= high).all())
            self.assertTrue((out[:, i, 4] >= thin).all() and (out[:, i, 4] <= thick).all())

    def test_noise_free_s1(self):
        for name, expected in [('hip', 9.5036245499), ('knee', 12.6520213979)]:
            trial = Joint(name, RANGES[name], seed=0)
            for _ in range(SAMPLES):
                trial.step()
            self.assertAlmostEqual(trial.metrics()['tv_V_s'], expected, places=6)

    def test_invalid_ranges(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'invalid.json'
            path.write_text(json.dumps(RANGES), encoding='utf-8')
            self.assertEqual(read_ranges(path), {k: tuple(v) for k, v in RANGES.items()})
            for bad in [None, [1,2], [8,4.625,200,425], [1.25,8,0,350],
                        [4.625,8,200,200], [4.625,float('nan'),200,425]]:
                path.write_text(json.dumps({'hip':bad,'knee':[5.75,8,200,350]}))
                with self.assertRaises(ValueError):
                    read_ranges(path)
