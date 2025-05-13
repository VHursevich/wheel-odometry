#include "odometry.hpp"
#include <cassert>
int main() {
  Pose a{};
  assert(advance(a, 1, 1, .4).x == 1);
  assert(advance(a, -.2, .2, .4).yaw == 1);
  auto b = advance(a, 0, std::acos(-1.), 2);
  assert(std::abs(b.x - 1) < 1e-12 && std::abs(b.y - 1) < 1e-12);
  auto c = advance(b, 0, -std::acos(-1.), 2);
  assert(std::hypot(c.x, c.y) < 1e-12);
  try {
    advance(a, 1, 1, 0);
    assert(false);
  } catch (const std::invalid_argument &) {
  }
}
