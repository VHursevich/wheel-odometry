"""Measure odometry drift at held-out corners of two rectangular laps."""

import csv
import math
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


def errors(model):
    trace = subprocess.check_output(
        ["./odometer", "trace", model, "track/counts.csv"], text=True
    )
    poses = {r["ms"]: r for r in csv.DictReader(trace.splitlines())}
    with Path("track/corners.csv").open() as reference:
        for point in csv.DictReader(reference):
            at = poses[point["ms"]]
            dx, dy, angle = [
                float(at[key]) - float(point[key]) for key in ("x_m", "y_m", "yaw_rad")
            ]
            yield (
                int(point["ms"]),
                math.hypot(dx, dy),
                math.degrees(math.remainder(angle, 2 * math.pi)),
            )


def main():
    with TemporaryDirectory() as folder:
        model = Path(folder) / "model.csv"
        model.write_bytes(
            subprocess.check_output(["./odometer", "fit", "track/survey.csv"])
        )
        nominal = list(errors("track/nominal.csv"))
        fitted = list(errors(model))
        print(" time | nominal position  heading | fitted position  heading")
        for (t, a, da), (_, b, db) in zip(nominal, fitted):
            print(
                f"{t / 1000:4.1f}s | {a:13.4f} m {da:+7.2f}° | {b:12.4f} m {db:+7.2f}°"
            )


if __name__ == "__main__":
    main()
