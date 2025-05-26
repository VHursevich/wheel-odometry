# Two wheels, one pose

The controller assumes both wheels travel 0.46 mm per tick. The simulated left wheel actually travels 0.470 mm and the right one 0.456 mm. After two laps around a 3 × 2 m rectangle the controller thinks it stopped **1.68 m** away from the starting point.

```sh
make demo
```

The demo fits the wheel scales and effective track width on [eight surveyed runs](track/survey.csv). It then integrates a [different counter recording](track/counts.csv) twice and compares the two tracks with independently specified corner coordinates.

| Elapsed time | Nominal position error | Fitted position error | Nominal heading error | Fitted heading error |
| ---: | ---: | ---: | ---: | ---: |
| 5 s | 0.3035 m | 0.0002 m | +9.33° | −0.00° |
| 18 s | 0.8692 m | 0.0012 m | +29.72° | +0.04° |
| 36 s | 1.6803 m | 0.0024 m | +59.44° | +0.08° |

These results are for an idealized [integer encoder simulation](track/generate.py). The survey and replay share fixed mechanical parameters. Slip, backlash and inaccurate reference measurements will affect a physical drive.

## Fit a drive

```sh
make odometer
./odometer fit track/survey.csv > model.csv
./odometer trace model.csv track/counts.csv > poses.csv
```

Supply one survey run per CSV row with signed tick increments, measured **signed centerline arc length** in metres, unwrapped heading change in radians and positive tolerance in metres. Include straight runs, reverse travel and turns in both directions. The fit solves these equations for left and right metres per tick and track width.

```text
left_ticks  × left_scale  + turn × track / 2 = distance
right_ticks × right_scale − turn × track / 2 = distance
```

[The calibration routine](calibration.hpp) scales each pair of rows by inverse tolerance and triangularizes them with Givens rotations. The norm of the pair of wheel errors must stay within tolerance for every accepted run. If that fails, the fitter tries leaving each run out in turn. It accepts a correction only when exactly one omission explains all remaining measurements. In this example the fifth run contains 110 extra right ticks. The program reports that omission on stderr.

Provide 3–500 runs. Straight runs alone cannot identify track width. The fit rejects rank-deficient or inconsistent surveys. Increasing tolerance can mask a bad run.

## Replay absolute encoders

The trace file starts with `ms,left_count,right_count`. Supply strictly increasing nonnegative millisecond timestamps and unsigned 16-bit counters. The first sample sets the origin. Every subsequent row reports the pose at that instant and the average forward and angular velocity over the preceding interval.

The decoder takes the shortest signed difference modulo 65,536. Sample often enough for each wheel to travel **fewer than 32,768 ticks** between readings. Exactly half a turn of the counter is ambiguous and rejected. Larger increments can silently alias to the wrong direction. A malformed record stops processing with exit 2, leaving any earlier rows already written.

## Use the integrator directly

```cpp
#include "odometry.hpp"
Pose p{0, 0, 0};
p = advance(p, 0.30, 0.32, 0.44);
```

Supply signed distances traveled by the left and right wheels and the distance between wheels in the same units. The x axis points forward at heading zero. Positive angles turn left.

For a constant wheel speed ratio the center follows an arc. Scaling the midpoint direction by sinc of half the turn recovers its chord and avoids dividing by the tiny difference between nearly equal wheel distances. There is no correction for slip.

Build with Make and C++17. Run `make test` with Python 3.10+ for motion and rollover checks, 350 generated calibration problems with injected errors, and the CSV pipeline.
