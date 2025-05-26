"""Generate integer encoders and reference corner positions independently."""

import csv
from math import pi
from pathlib import Path

HERE = Path(__file__).parent
LEFT = 0.000470
RIGHT = 0.000456
TRACK = 0.442


def save(name, lines):
    with (HERE / name).open("w", newline="") as stream:
        csv.writer(stream, lineterminator="\n").writerows(lines)


def ticks(s, angle):
    return round((s - angle * TRACK / 2) / LEFT), round((s + angle * TRACK / 2) / RIGHT)


def survey():
    rows = [["left_ticks", "right_ticks", "distance_m", "turn_rad", "tolerance_m"]]
    for i, (s, theta) in enumerate(
        [(3, 0), (-2, 0), (0, pi), (0, -pi), (1.2, 1.3), (0.9, -1.8), (-1, 0.8), (4, 0)]
    ):
        l, r = ticks(s, theta)
        if i == 4:
            r += 110
        rows.append([l, r, s, f"{theta:.10f}", 0.001])
    save("survey.csv", rows)
    save(
        "nominal.csv",
        [["left_m_per_tick", "right_m_per_tick", "track_m"], [0.00046, 0.00046, 0.45]],
    )


def laps():
    ms, left, right = 0, 65030, 38
    log = [["ms", "left_count", "right_count"], [ms, left, right]]
    landmarks = [["ms", "x_m", "y_m", "yaw_rad"], [0, 0, 0, 0]]

    def move(s, turn, n):
        nonlocal ms, left, right
        for j in range(1, n + 1):
            l, r = ticks(s * j / n, turn * j / n)
            ms += 200
            log.append([ms, (left + l) % 65536, (right + r) % 65536])
        left += l
        right += r

    for _ in range(2):
        for s, x, y, yaw in [
            (3, 3, 0, pi / 2),
            (2, 3, 2, pi),
            (3, 0, 2, -pi / 2),
            (2, 0, 0, 0),
        ]:
            move(s, 0, round(s * 5))
            move(0, pi / 2, 10)
            landmarks.append([ms, x, y, f"{yaw:.10f}"])
    save("counts.csv", log)
    save("corners.csv", landmarks)


if __name__ == "__main__":
    survey()
    laps()
