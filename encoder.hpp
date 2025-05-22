#pragma once
#include "calibration.hpp"
#include "odometry.hpp"
#include <cstdint>

namespace drive {
struct Reading {
  int64_t milliseconds;
  int left_count, right_count;
};

inline int increment(int old_count, int new_count) {
  if (std::min(old_count, new_count) < 0 ||
      std::max(old_count, new_count) > 65535)
    throw std::invalid_argument("encoder must be in [0,65535]");
  int raw = new_count - old_count;
  if (std::abs(raw) == 32768)
    throw std::invalid_argument("ambiguous counter wrap");
  if (raw > 32768)
    raw -= 65536;
  if (raw < -32768)
    raw += 65536;
  return raw;
}

struct Frame {
  Pose pose;
  double speed, turn_rate;
};

class Recorder {
  Model model;
  Reading previous{};
  bool first = true;
  Pose pose{};

public:
  explicit Recorder(Model m) : model(m) { model.check(); }
  Frame observe(Reading next) {
    if (next.milliseconds < 0 ||
        (!first && next.milliseconds <= previous.milliseconds))
      throw std::invalid_argument(
          "expected nonnegative, strictly increasing timestamps");
    if (first) {
      increment(next.left_count, next.left_count);
      increment(next.right_count, next.right_count);
      first = false;
      previous = next;
      return {pose, 0, 0};
    }
    double l = increment(previous.left_count, next.left_count) * model.left;
    double r = increment(previous.right_count, next.right_count) * model.right;
    double seconds = (next.milliseconds - previous.milliseconds) / 1000.;
    previous = next;
    pose = advance(pose, l, r, model.track);
    return {pose, (l + r) / (2 * seconds), (r - l) / (seconds * model.track)};
  }
};
} // namespace drive
