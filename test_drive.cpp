#include "encoder.hpp"
#include <cassert>
#include <random>

using namespace drive;
template <class F> void reject(F attempt) {
  try {
    attempt();
    assert(false);
  } catch (const std::invalid_argument &) {
  }
}

int main() {
  assert(increment(65534, 2) == 4 && increment(2, 65534) == -4);
  reject([] { increment(0, 32768); });
  reject([] { increment(123, 65536); });
  Recorder trace({.001, .001, .4});
  trace.observe({500, 65530, 65530});
  auto b = trace.observe({1000, 4, 4});
  assert(std::abs(b.pose.x - .01) < 1e-12 && std::abs(b.speed - .02) < 1e-12);
  reject([&] { trace.observe({1000, 5, 5}); });
  reject([&] { trace.observe({1100, 10, 32772}); });
  auto c = trace.observe({1300, 65530, 65530});
  assert(std::abs(c.pose.x) < 1e-12);
  reject([] { calibrate(std::vector<Run>(5, {100, 100, 1, 0, .001})); });

  std::mt19937 rng(944);
  std::uniform_real_distribution<double> unit(.5, 1.5);
  for (int trial = 0; trial < 350; trial++) {
    Model true_model{unit(rng) * .001, unit(rng) * .001, unit(rng) * .4};
    std::vector<Run> runs;
    for (int k = 0; k < 10; ++k) {
      double l = (unit(rng) - 1) * 6000, r = (unit(rng) - 1) * 6000;
      double dl = l * true_model.left, dr = r * true_model.right;
      runs.push_back({l, r, (dl + dr) / 2, (dr - dl) / true_model.track, 1e-5});
    }
    auto exact = calibrate(runs);
    assert(exact.omitted == 0 && exact.rms < 1e-10);
    int fault = trial % 10;
    runs[fault].distance += .2;
    auto fixed = calibrate(runs);
    assert(fixed.omitted == size_t(fault + 1));
    assert(std::abs(fixed.model.track - true_model.track) < 1e-10);
    assert(std::abs(fixed.model.left - true_model.left) < 1e-12);
    assert(std::abs(fixed.model.right - true_model.right) < 1e-12);
    runs[(fault + 1) % 10].distance -= .2;
    reject([&] { calibrate(runs); });
  }
}
