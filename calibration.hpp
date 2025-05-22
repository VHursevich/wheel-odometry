#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace drive {
struct Model {
  double left, right, track;

  void check() const {
    for (double d : {left, right, track})
      if (!std::isfinite(d) || d <= 0 || d > 100)
        throw std::invalid_argument("invalid drive dimensions");
  }
};

struct Run {
  double left_ticks, right_ticks, distance, turn, tolerance;
  void check() const {
    for (double d : {left_ticks, right_ticks, distance, turn, tolerance})
      if (!std::isfinite(d) || std::abs(d) > 1e9)
        throw std::invalid_argument("invalid calibration measurement");
    if (tolerance < 1e-8)
      throw std::invalid_argument("positive wheel tolerance required");
  }
};

namespace detail {
// Eliminate each new row against the existing upper triangle by Givens
// rotations. The last column carries the transformed right-hand side.
class QR {
  using Row = std::array<double, 4>;
  std::array<Row, 3> r{};

public:
  void append(Row row) {
    for (int k = 0; k < 3; ++k) {
      double norm = std::hypot(r[k][k], row[k]);
      if (norm == 0)
        continue;
      double c = r[k][k] / norm, s = row[k] / norm;
      for (int j = k; j < 4; ++j) {
        double old = r[k][j];
        r[k][j] = c * old + s * row[j];
        row[j] = -s * old + c * row[j];
      }
    }
  }

  Model solve() const {
    std::array<double, 3> x{};
    for (int i = 2; i >= 0; --i) {
      // Test each pivot against its own column scale. Ticks and radians
      // can differ by several orders of magnitude in a normal recording.
      double scale = 0;
      for (int k = 0; k <= i; ++k)
        scale = std::hypot(scale, r[k][i]);
      if (std::abs(r[i][i]) <= scale * 1e-8)
        throw std::invalid_argument(
            "insufficient excitation: include straight motion and turns");
      double rhs = r[i][3];
      for (int k = i + 1; k < 3; ++k)
        rhs -= r[i][k] * x[k];
      x[i] = rhs / r[i][i];
    }
    Model m{x[0], x[1], x[2]};
    m.check();
    return m;
  }
};

inline Model solve(const std::vector<Run> &runs, size_t excluded) {
  QR qr;
  for (size_t i = 0; i < runs.size(); ++i)
    if (i != excluded) {
      const auto &r = runs[i];
      double k = 1 / r.tolerance;
      qr.append({r.left_ticks * k, 0, r.turn * k / 2, r.distance * k});
      qr.append({0, r.right_ticks * k, -r.turn * k / 2, r.distance * k});
    }
  return qr.solve();
}
} // namespace detail

inline double residual(const Model &m, const Run &run) {
  double half = m.track * run.turn / 2;
  double left = run.left_ticks * m.left - run.distance + half;
  double right = run.right_ticks * m.right - run.distance - half;
  return std::hypot(left, right);
}

struct Fit {
  Model model;
  // Zero means no excluded run. Otherwise this is the one-based data row.
  size_t omitted;
  double rms;
};

inline Fit calibrate(const std::vector<Run> &runs) {
  if (runs.size() < 3 || runs.size() > 500)
    throw std::invalid_argument("provide 3..500 survey runs");
  for (const auto &r : runs)
    r.check();
  const size_t n = runs.size();
  // Prefer all observations. Only discard a run when the full fit fails
  // tolerance and exactly one leave-one-out fit explains every other run.
  Fit answer{};
  size_t acceptable = 0;
  bool full_rank = false;
  for (size_t trial = 0; trial <= n; ++trial) {
    size_t excluded = (trial == 0 ? n : trial - 1);
    Model m{};
    try {
      m = detail::solve(runs, excluded);
      full_rank = true;
    } catch (const std::invalid_argument &) {
      continue;
    }
    bool ok = true;
    double total = 0;
    for (size_t j = 0; j < n; ++j) {
      double e = residual(m, runs[j]);
      if (j == excluded) {
        if (e <= runs[j].tolerance)
          ok = false;
      } else {
        total += e * e;
        if (e > runs[j].tolerance)
          ok = false;
      }
    }
    if (!ok)
      continue;
    answer = {m, trial, std::sqrt(total / (trial ? n - 1 : n))};
    if (trial == 0)
      return answer;
    ++acceptable;
  }
  if (!full_rank)
    throw std::invalid_argument(
        "invalid geometry: include straight runs and turns");
  if (acceptable != 1)
    throw std::invalid_argument(
        "survey inconsistent or ambiguous: repeat the measurements");
  return answer;
}
} // namespace drive
