import csv
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from compare import errors


class Cli(unittest.TestCase):
    def test_survey(self):
        with TemporaryDirectory() as folder:
            run = subprocess.run(
                ["./odometer", "fit", "track/survey.csv"],
                capture_output=True,
                check=True,
                text=True,
            )
            self.assertIn("excluded run 5,", run.stderr)
            row = next(csv.DictReader(run.stdout.splitlines()))
            self.assertAlmostEqual(float(row["left_m_per_tick"]), 0.000470, places=7)
            self.assertAlmostEqual(float(row["right_m_per_tick"]), 0.000456, places=7)
            self.assertAlmostEqual(float(row["track_m"]), 0.442, places=4)
            model = Path(folder) / "model.csv"
            model.write_text(run.stdout)
            corners = list(errors(model))
            self.assertEqual(len(corners), 9)
            self.assertLess(max(v for _, v, _ in corners), 0.01)
            self.assertGreater(list(errors("track/nominal.csv"))[-1][1], 1.5)

    def test_corrupt_counters(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "log.csv"
            for bad in [
                "12,0,1.2",
                "12,0,1,2",
                "12,0,-1",
                "11,0,0",
                "13,32768,1",
                "13,,",
            ]:
                with self.subTest(bad=bad):
                    path.write_text("ms,left_count,right_count\n11,0,0\n" + bad + "\n")
                    run = subprocess.run(
                        ["./odometer", "trace", "track/nominal.csv", path],
                        check=False,
                        capture_output=True,
                    )
                    self.assertEqual(run.returncode, 2)

    def test_nonidentifiable(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "straight.csv"
            path.write_text(
                "left_ticks,right_ticks,distance_m,turn_rad,tolerance_m\n"
                + "5,5,1,0,0.01\n" * 5
            )
            run = subprocess.run(
                ["./odometer", "fit", path], check=False, capture_output=True
            )
            self.assertEqual(run.returncode, 2)
            self.assertIn(b"straight runs and turns", run.stderr)
