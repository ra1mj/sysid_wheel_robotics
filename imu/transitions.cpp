#include "imu.hpp"
#include <cmath>
#include <iostream>
#include <numeric>
#include <stdexcept>
namespace imu {
namespace {
V cross(const V &x, const V &y) {
  return {x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2],
          x[0] * y[1] - x[1] * y[0]};
}
// A fixed world vector in sensor coordinates satisfies v_dot = -omega x v.
// Exponentiate each measured body rotation. Only tilt, not yaw, is observable.
double angle(const Log &log, const Segment &from, const Segment &to) {
  V v = from.target;
  double dt0 = from.mean.time / (from.end - from.first);
  for (size_t i = from.end; i < to.first; i++) {
    auto &row = log.rows[i];
    double dt = log.rows[i + 1].time - row.time;
    if (dt < .5 * dt0 || dt > 1.5 * dt0)
      throw std::runtime_error("gap in transition samples");
    advanceGravity(v, row.w, dt);
  }
  return atan2(norm(cross(v, to.target)),
               std::inner_product(v.begin(), v.end(), to.target.begin(), 0.0)) *
         180 / acos(-1.);
}
} // namespace
double advanceGravity(V &v, const V &w, double dt) {
  V axis = w;
  double rate = norm(axis);
  if (!rate)
    return 0;
  for (auto &x : axis)
    x /= rate;
  auto a = cross(axis, v), b = cross(axis, a);
  double theta = rate * dt;
  for (int j = 0; j < 3; j++)
    v[j] += -sin(theta) * a[j] + (1 - cos(theta)) * b[j];
  return theta;
}
void transitions(Log &log, const Profile &profile,
                 const std::vector<Segment> &refs) {
  if (refs.size() < 2)
    throw std::runtime_error("need at least two static references");
  std::vector<double> before;
  for (size_t i = 1; i < refs.size(); i++) {
    auto &a = refs[i - 1];
    auto &b = refs[i];
    if (a.kind != "pose" || b.kind != "pose" || b.first <= a.end)
      throw std::runtime_error("supply separated static poses only");
    before.push_back(angle(log, a, b));
  }
  apply(profile, log);
  std::cout << "first,end,raw_deg,corrected_deg\n";
  for (size_t i = 1; i < refs.size(); i++) {
    auto &a = refs[i - 1];
    auto &b = refs[i];
    std::cout << a.end << ',' << b.first << ',' << before[i - 1] << ','
              << angle(log, a, b) << '\n';
  }
}
} // namespace imu
