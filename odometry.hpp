#pragma once
#include <cmath>
#include <stdexcept>
struct Pose {
  double x, y, yaw;
};
inline Pose advance(Pose p, double left, double right, double track) {
  if (!std::isfinite(track) || track <= 0 || !std::isfinite(left) ||
      !std::isfinite(right))
    throw std::invalid_argument("invalid wheel measurement");
  double half = (right - left) / (2 * track);
  double sinc =
      std::abs(half) < 1e-5 ? 1 - half * half / 6 : std::sin(half) / half;
  double chord = (left + right) * .5 * sinc;
  return {p.x + chord * std::cos(p.yaw + half),
          p.y + chord * std::sin(p.yaw + half),
          std::remainder(p.yaw + 2 * half, 2 * std::acos(-1.0))};
}
