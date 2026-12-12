#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace sid {
// Largest root on [low, high], for a continuous piecewise quadratic balance.
// The caller supplies every interior change of saturation or power direction.
// Piecewise intervals need not be monotonic, especially during regeneration.
template <class F>
double highRoot(double low, double high, std::vector<double> &&points,
                F balance) {
  constexpr double invalid = std::numeric_limits<double>::quiet_NaN();
  constexpr double eps = 64 * std::numeric_limits<double>::epsilon();
  if (!(low <= high) || !std::isfinite(high - low))
    return invalid;
  points.erase(std::remove_if(points.begin(), points.end(),
                              [&](double x) { return !(low < x && x < high); }),
               points.end());
  points.push_back(low);
  std::sort(points.begin(), points.end());
  points.erase(std::unique(points.begin(), points.end()), points.end());

  double right = high, fr = balance(right);
  if (!std::isfinite(fr) || fr > 0)
    return invalid;
  if (fr == 0)
    return right;
  for (auto it = points.rbegin(); it != points.rend(); ++it) {
    const double left = *it, width = right - left;
    const double fl = balance(left), fm = balance(left + .5 * width);
    if (!std::isfinite(fl) || !std::isfinite(fm))
      return invalid;
    const double scale = std::max({std::abs(fl), std::abs(fm), std::abs(fr)});
    // y = (right - voltage) / width.  Interpolate a*y^2 + b*y + c
    // at y=0, 1/2, 1. Normalize before differencing to avoid overflow.
    const double c = fr / scale, end = fl / scale;
    const double a = 2 * (c + end - 2 * (fm / scale));
    const double b = end - c - a;
    const double disc = std::fma(b, b, -4 * a * c);
    if (disc >= -eps * (b * b + std::abs(4 * a * c))) {
      // q-form avoids catastrophic cancellation for roots near y=0.
      // It also gives the finite root c/q when the segment is linear.
      const double q =
          -.5 * (b + std::copysign(std::sqrt(std::max(0., disc)), b));
      double y = 2;
      auto accept = [&](double numerator, double denominator) {
        if (denominator == 0)
          return;
        const double v = numerator / denominator;
        if (v >= -eps && v <= 1 + eps)
          y = std::min(y, std::clamp(v, 0., 1.));
      };
      accept(q, a);
      accept(c, q);
      if (y <= 1)
        return std::clamp(std::fma(-width, y, right), left, right);
    }
    if (fl == 0)
      return left;
    if (fl > 0) {
      // Rounding can move a nearly repeated root just outside the interval.
      // Opposite endpoint signs guarantee a bracket for the original function.
      double lo = left, hi = right;
      for (int i = 0; i < 64; ++i) {
        const double mid = lo + .5 * (hi - lo);
        const double f = balance(mid);
        if (!std::isfinite(f))
          return invalid;
        if (f >= 0)
          lo = mid;
        else
          hi = mid;
      }
      return lo + .5 * (hi - lo);
    }
    right = left;
    fr = fl;
  }
  return invalid;
}
} // namespace sid
