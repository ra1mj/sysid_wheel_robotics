#pragma once
#include <array>
#include <cmath>
#include <stdexcept>

namespace lsq {
// Streaming Givens QR on [X | y]. Only the first n predictors are active;
// y always occupies the last slot so one row type serves several model orders.
template <int N> struct QR {
  using Row = std::array<double, N + 1>;
  std::array<Row, N> r{};
  int n;

  explicit QR(int columns) : n(columns) {
    if (n <= 0 || n > N)
      throw std::invalid_argument("invalid regression dimension");
  }

  // Scale new row and previous factor by the supplied square-root weights.
  // Return the residual component for streaming sums of squared errors.
  double add(Row x, double weight = 1., double decay = 1.) {
    if (weight != 1.)
      for (double &v : x)
        v *= weight;
    for (int j = 0; j < n; ++j) {
      if (decay != 1.)
        for (double &v : r[j])
          v *= decay;
      if (x[j] == 0)
        continue;
      // Use scaled hypot when squaring would overflow or lose precision.
      double square = r[j][j] * r[j][j] + x[j] * x[j];
      double h =
          std::isnormal(square) ? std::sqrt(square) : std::hypot(r[j][j], x[j]);
      double c = r[j][j] / h, s = x[j] / h;
      r[j][j] = h;
      auto rotate = [&](int k) {
        double old = r[j][k];
        r[j][k] = c * old + s * x[k];
        x[k] = c * x[k] - s * old;
      };
      for (int k = j + 1; k < n; k++)
        rotate(k);
      rotate(N);
    }
    return x[N];
  }

  double columnNorm(int j) const {
    double length = 0;
    for (int i = 0; i <= j; ++i)
      length = std::hypot(length, r[i][j]);
    return length;
  }

  Row backsolve(Row rhs) const {
    for (int j = n - 1; j >= 0; --j) {
      for (int k = j + 1; k < n; ++k)
        rhs[j] -= r[j][k] * rhs[k];
      rhs[j] /= r[j][j];
    }
    return rhs;
  }

  template <class Error>
  Row solve(double relative, double absolute, const Error &failure) const {
    Row x{};
    for (int j = 0; j < n; ++j) {
      if (!(r[j][j] > absolute && r[j][j] > relative * columnNorm(j)))
        throw failure;
      x[j] = r[j][N];
    }
    x = backsolve(x);
    for (double v : x)
      if (!std::isfinite(v))
        throw failure;
    return x;
  }
};
} // namespace lsq
