"""Standalone checks for the simulated joint tuner. No ROS master is needed."""

import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from lle2026_bayesian import tuning


class TestTuning(unittest.TestCase):
    """Check the search decisions, physical scoring and published intervals."""

    def test_measured_rectangle(self):
        mask = np.zeros((19, 29), dtype=bool)
        mask[1, 1:5] = True
        self.assertIsNone(tuning._largest_rectangle(mask))
        mask[2:4, 1:5] = True
        self.assertEqual(tuning._largest_rectangle(mask), [1.625, 2.375, 225, 300])
        mask[2, 3] = False  # This interior point can no longer be enclosed.
        self.assertEqual(tuning._largest_rectangle(mask), [1.625, 2.375, 225, 250])

    def test_initial_trials_and_budget(self):
        # Adaptive selection must never precompute a grid or use hidden scores.
        with patch.object(tuning, "_exhaustive", side_effect=AssertionError):
            r = tuning.tune("hip", budget=5)
        self.assertIsNone(r["ranges"])
        self.assertEqual(r["evaluations"], 5)
        self.assertEqual(
            [(p["gain_v"], p["phi_deg_s2"]) for p in r["trials"]],
            [(1.25, 200), (1.25, 900), (8, 200), (8, 900), (4.625, 550)],
        )
        self.assertAlmostEqual(r["trials"][0]["rmse_deg"], 0.081073279286631, places=11)

    def test_bad_configuration(self):
        for options in ({"budget": 4}, {"budget": 552}, {"budget": 5.5},
                        {"verify": True, "full_grid": True}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                tuning.tune("knee", **options)
        with self.assertRaises(ValueError):
            tuning.tune("ankle")

    def test_failed_search_preserves_existing_file(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "ranges.json"
            output.write_text("previous", encoding="utf-8")
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                tuning.main(["--output", str(output), "--budget", "5"])
            self.assertEqual(output.read_text(encoding="utf-8"), "previous")

    def test_verified_cli(self):
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / "nested" / "ranges.json"
            tuning.main(["--output", str(output), "--verify"])
            doc = json.loads(output.read_text(encoding="utf-8"))
        cases = {
            "hip": ([4.625, 8, 200, 425], 160, 100),
            "knee": ([5.75, 8, 200, 350], 126, 49),
        }
        for joint, (box, count, enclosed) in cases.items():
            with self.subTest(joint=joint):
                self.assertEqual(doc[joint], box)
                result = doc["metadata"]["joints"][joint]
                self.assertEqual(result["evaluations"], count)
                check = result["verification"]
                self.assertTrue(check["passed"])
                self.assertEqual(check["evaluations"], 551)
                self.assertEqual(check["ranges"], box)
                tested = {(t["gain_v"], t["phi_deg_s2"]): t["score"]
                          for t in result["trials"]}
                self.assertEqual(len(tested), count)
                points = tuning.GRID[tuning._inside(box)]
                self.assertEqual(len(points), enclosed)
                for gain, phi in points:
                    self.assertLessEqual(tested[gain, phi], 1.0)

    def test_independent_exhaustive_run(self):
        with patch.object(tuning, "_adaptive", side_effect=AssertionError):
            result = tuning.tune("knee", full_grid=True)
        self.assertEqual(result["ranges"], [5.75, 8, 200, 350])
        self.assertEqual(result["evaluations"], 551)
        self.assertEqual(sum(t["score"] <= 1 for t in result["trials"]), 89)


if __name__ == "__main__":
    unittest.main()
