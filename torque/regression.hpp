#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>
namespace regression {
using namespace std;
template <int N> using Row = array<double, N + 1>;
template <int N> struct Fit {
  Row<N> beta{};
  double condition;
};

// QR-based square-root RLS. Each update rotates one new equation into
// the triangular factor of [X | y]. Forgetting scales *both* X and y.
template <int N> class Factor {
  using Row = regression::Row<N>;
  array<Row, N> r{};
  int n;

  Row solve(Row rhs) const {
    for (int j = n - 1; j >= 0; --j) {
      for (int k = j + 1; k < n; ++k)
        rhs[j] -= r[j][k] * rhs[k];
      rhs[j] /= r[j][j];
    }
    return rhs;
  }

public:
  explicit Factor(int columns) : n(columns) {}
  void add(Row x, double weight, double forget) {
    for (double &v : x)
      v *= sqrt(weight);
    for (int j = 0; j < n; ++j) {
      for (double &v : r[j])
        v *= sqrt(forget);
      if (x[j] == 0)
        continue;
      double norm = hypot(r[j][j], x[j]);
      double c = r[j][j] / norm, s = x[j] / norm;
      for (int k = j; k <= N; ++k) {
        double old = r[j][k];
        r[j][k] = c * old + s * x[k];
        x[k] = c * x[k] - s * old;
      }
    }
  }

  Fit<N> finish() const {
    // Condition number in infinity norm of R with unit-length columns.
    // Normalize so the check is independent of measurement units.
    constexpr auto singular =
        "insufficient excitation: vary speed, direction, acceleration and pose";
    Row scale{}, sums{}, inverse_sums{}, rhs{};
    for (int j = 0; j < n; ++j) {
      for (int i = 0; i <= j; ++i)
        scale[j] = hypot(scale[j], r[i][j]);
      if (!isfinite(scale[j]) || !(r[j][j] > 1e-10 * scale[j]))
        throw runtime_error(singular);
      rhs[j] = r[j][N];
    }
    for (int j = 0; j < n; ++j) {
      Row e{};
      e[j] = 1;
      auto column = solve(e);
      for (int i = 0; i < n; ++i) {
        sums[i] += abs(r[i][j]) / scale[j];
        inverse_sums[i] += abs(column[i]) * scale[i];
      }
    }
    double condition = *max_element(sums.begin(), sums.end()) *
                       *max_element(inverse_sums.begin(), inverse_sums.end());
    if (!isfinite(condition) || condition > 1e8)
      throw runtime_error(singular);
    return {solve(rhs), condition};
  }
};

template <int N> double error(const Row<N> &x, const Row<N> &b) {
  double residual = inner_product(x.begin(), x.begin() + N, b.begin(), -x[N]);
  if (!isfinite(residual))
    throw runtime_error("non-finite residual; check units and data");
  return residual;
}

inline double median(vector<double> x) {
  auto middle = x.begin() + x.size() / 2;
  nth_element(x.begin(), middle, x.end());
  return x.size() % 2 ? *middle
                      : .5 * (*middle + *max_element(x.begin(), middle));
}

template <int N>
Fit<N> estimate(const vector<Row<N>> &rows, int n, double forget, bool robust) {
  if (n < 1 || n > N || rows.empty())
    throw runtime_error("invalid regression dimension");
  Factor<N> qr(n);
  for (const auto &row : rows)
    qr.add(row, 1., forget);
  Fit<N> fit = qr.finish();
  if (!robust)
    return fit;

  for (int iter = 0; iter < 50; ++iter) {
    vector<double> residuals;
    for (const auto &row : rows)
      residuals.push_back(error<N>(row, fit.beta));
    double center = median(residuals);
    for (double &v : residuals)
      v = abs(v - center);
    double cutoff = max(1e-12, 1.345 * 1.4826 * median(residuals));
    Factor<N> weighted(n);
    for (const auto &row : rows) {
      double magnitude = abs(error<N>(row, fit.beta));
      weighted.add(row, magnitude <= cutoff ? 1. : cutoff / magnitude, 1.);
    }
    auto next = weighted.finish();
    bool done = true;
    for (int j = 0; j < n; ++j)
      if (abs(fit.beta[j] - next.beta[j]) > 1e-10 * (1. + abs(next.beta[j])))
        done = false;
    fit = next;
    if (done)
      return fit;
  }
  cerr << "warning: Huber IRLS reached iteration limit\n";
  return fit;
}

} // namespace regression
